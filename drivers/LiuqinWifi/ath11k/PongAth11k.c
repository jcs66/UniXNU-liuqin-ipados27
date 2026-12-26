/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Linux ath11k PCI/MHI + UniXNU's shared dispatcher/station ABI. */
#include "lx_pci.h"
#include "lx_plat.h"
#include "nw_board.h"
#include "nw_wifi.h"
#include "nw_mac80211.h"
#include "nw_sta.h"
#include "nw_events.h"
#include "nw_qrtr.h"
#include <net/mac80211.h>
#include "core.h"
#include "debug.h"
#include "wmi.h"
#include <linux/mhi.h>

int pong_ath11k_pci_init(void);
void pong_ath11k_pci_exit(void);
int mhi_init_hook(void);
int nw_qrtr_mhi_register(void);
void nw_qrtr_mhi_unregister(void);
void lx_irq_raise_all(void);
unsigned lx_next_wait_ms(unsigned maximum);

struct nw_wifi_stats nw_wifi_stats;
static int running;
static struct ieee80211_hw *registered_hw;
static int firmware_error;
static u32 last_wmi[8], wmi_count;
/* Registration is called inside QMI's core bring-up work. Starting the MAC
 * there reenters a half-registered driver through the cooperative waits.
 * Consume this notification only after core bring-up has unwound. */
static void registered(struct ieee80211_hw *hw) { registered_hw = hw; }
static int station_identity(struct ieee80211_hw *hw)
{
    if (is_valid_ether_addr(hw->wiphy->perm_addr)) return 0;
    const u8 *data; size_t bytes;
    if (!lx_plat->fw_get || lx_plat->fw_get("wlan_mac.bin", &data, &bytes)) return -ENODEV;
    size_t start=0;
    for (size_t i=0;i<bytes;i++) if(data[i]=='=') start=i+1;
    u8 address[6]={0};unsigned count=0;
    for(size_t i=start;i<bytes && count<12;i++) {
        u8 c=data[i];int value=c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:c>='A'&&c<='F'?c-'A'+10:-1;
        if(value<0) {if(count)break;continue;}
        address[count/2]=(address[count/2]<<4)|value;count++;
    }
    if(count!=12 || !is_valid_ether_addr(address)) return -EINVAL;
    struct ath11k *ar=hw->priv;
    memcpy(hw->wiphy->perm_addr,address,6);memcpy(ar->mac_addr,address,6);
    lx_log(6,"Pong: installed board station identity before WMI vdev creation");
    return 0;
}
void pong_ath11k_wmi_submitted(u32 id)
{ last_wmi[wmi_count++ % ARRAY_SIZE(last_wmi)] = id; }
int nw_wifi_firmware_error(void) { return firmware_error; }
void pong_ath11k_mhi_failed(struct mhi_controller *controller, int reason)
{
    if (firmware_error) return;
    firmware_error = -EIO;
    struct ath11k_base *ab = dev_get_drvdata(controller->cntrl_dev);
    set_bit(ATH11K_FLAG_CRASH_FLUSH, &ab->dev_flags);
    nw_wifi_stats.last_err = firmware_error;
    lx_log(3, "Pong QCA6490 firmware stopped: MHI reason=%d, WMI submitted=%u", reason, wmi_count);
    for (u32 i = wmi_count > ARRAY_SIZE(last_wmi) ? wmi_count - ARRAY_SIZE(last_wmi) : 0; i < wmi_count; ++i)
        lx_log(3, "WMI before firmware stop: #%u command=0x%x", i + 1, last_wmi[i % ARRAY_SIZE(last_wmi)]);
}
static void receive(struct ieee80211_hw *hw, struct sk_buff *skb) { (void)hw; nw_sta_rx(skb); }
static void rx_flush(void) { if (nw_events.rx_flush) nw_events.rx_flush(); }
static void scanned(struct ieee80211_hw *hw, bool aborted) { (void)hw; nw_sta_scan_done(aborted); }
static const struct nw_wifi_hooks hooks = {
    .registered = registered, .rx = receive, .rx_flush = rx_flush, .scan_done = scanned,
    .beacon_loss = nw_sta_link_lost, .eapol_status = nw_sta_eapol_status,
};

int nw_wifi_start(const struct lx_platform *p, const struct nw_board *b)
{
    if (running || !p || !b || b->device_id != 0x1103 || !b->bar || b->bar_len < 0x200000 ||
        !p->now_ms || !p->sleep_ms || !p->poll || !p->log || !p->halt || !p->alloc || !p->free ||
        !p->dma_alloc || !p->dma_free || !p->dma_map || !p->dma_sync || !p->fw_get ||
        !b->cfg_read || !b->cfg_write || !b->msi_target || !b->map_phys) return -EINVAL;
    lx_plat = p; nw_board = b;
    /* Enable O(1) DMA skb buffer pool (4 MiB) so packet RX/TX bypasses
     * LiuqinWifiPlatform's linear-scan dmaAlloc/dmaFree + WC bzero path. */
    nw_wifi_buffer_pool_configure(4 * 1024 * 1024);
    /* The shared station queues Ethernet MSDUs with HW_80211_ENCAP.
     * Configure WMI/HTT for that same mode before firmware resource setup;
     * Linux's default NATIVE_WIFI clears vif offload while our TX still
     * supplies Ethernet, so the host/firmware contracts would disagree. */
    ath11k_frame_mode = ATH11K_HW_TXRX_ETHERNET;
    lx_root_init(); nw_qrtr_init(); nw_wifi_set_hooks(&hooks);
    int r = mhi_init_hook();
    if (r) return r;
    r = nw_qrtr_mhi_register();
    if (r) return r;
    nw_wifi_stats.stage = 1;
    r = pong_ath11k_pci_init();
    if (r) {
        nw_wifi_stats.last_err = r;
        nw_qrtr_mhi_unregister();
        nw_wifi_buffer_pool_configure(0);
        lx_log(3, "Pong ath11k PCI/MHI initialization failed: %d", r);
        return r;
    }
    /* Restore 512-byte PCIe MRRS (nw_pci.c clamps Device Control bits 14:12 to 128B). */
    {
        u32 ctl = 0;
        if (!b->cfg_read(0x80000008, 2, &ctl)) {
            u32 next = (ctl & ~0x7000u) | 0x2000u;
            if (next != ctl) {
                b->cfg_write(0x80000008, 2, next);
                u32 after = 0;
                b->cfg_read(0x80000008, 2, &after);
                lx_log(6, "pci: MRRS restored %04x -> %04x", ctl, after);
            }
        }
    }
    running = 1; nw_wifi_stats.stage = 2;
    return 0;
}
int nw_wifi_step(void)
{
    if (!running) return 0;
    const unsigned frames = nw_wifi_stats.frames;
    if (firmware_error) return firmware_error;
    lx_irq_raise_all(); lx_pump();
    if (firmware_error) return firmware_error;
    if (registered_hw && registered_hw == nw_wifi_hw()) {
        struct ath11k *ar = registered_hw->priv;
        if (test_bit(ATH11K_FLAG_REGISTERED, &ar->ab->dev_flags)) {
            struct ieee80211_hw *hw = registered_hw;
            registered_hw = NULL;
            int result=station_identity(hw);
            if(result) {nw_wifi_stats.last_err=result;firmware_error=result;return result;}
            nw_sta_ready(hw);
        }
    }
    if (firmware_error) return firmware_error;
    nw_sta_run();
    if (frames != nw_wifi_stats.frames) rx_flush();
    return frames != nw_wifi_stats.frames || nw_sta_tx_pending() || lx_next_wait_ms(1000) == 0;
}
unsigned nw_wifi_next_wait_ms(unsigned maximum)
{
    if (!running || firmware_error) return maximum;
    unsigned wait = lx_next_wait_ms(maximum);
    return wait > maximum ? maximum : wait;
}

static int applied_sta_ps = -1;
static bool applied_hw_filter;
static bool applied_arp_offload;
static uint8_t host_ipv4[4];
static bool host_ipv4_valid;

void nw_wifi_set_ipv4(const uint8_t ip4[4])
{
    if (!ip4 || (ip4[0] == 0 && ip4[1] == 0 && ip4[2] == 0 && ip4[3] == 0)) {
        host_ipv4_valid = false;
        memset(host_ipv4, 0, sizeof(host_ipv4));
        return;
    }
    memcpy(host_ipv4, ip4, 4);
    host_ipv4_valid = true;
}
int nw_wifi_apply_ps(int enable)
{
    if (!running || firmware_error) return 0;
    struct ieee80211_hw *hw = nw_wifi_hw();
    if (!hw || !hw->priv) return 0;
    struct ath11k *ar = hw->priv;
    if (!ar->ab || !ar->ab->hw_params.supports_sta_ps ||
        !test_bit(ATH11K_FLAG_REGISTERED, &ar->ab->dev_flags))
        return 0;
    const int want = enable ? 1 : 0;
    struct ath11k_vif *arvif = NULL;
    bool any_assoc = false;
    int last_ret = 0;
    mutex_lock(&ar->conf_mutex);
    list_for_each_entry(arvif, &ar->arvifs, list) {
        if (!arvif->vif || arvif->vif->type != NL80211_IFTYPE_STATION)
            continue;
        if (!arvif->is_started || !arvif->vif->cfg.assoc)
            continue;
        any_assoc = true;
        if (applied_sta_ps == want && arvif->ps == (bool)want)
            continue;
        if (want) {
            int r = ath11k_wmi_set_sta_ps_param(ar, arvif->vdev_id,
                                                WMI_STA_PS_PARAM_INACTIVITY_TIME, 100);
            if (r) {
                lx_log(4, "ath11k: sta ps inactivity_time failed vdev=%u ret=%d",
                       arvif->vdev_id, r);
                last_ret = r;
                continue;
            }
        }
        enum wmi_sta_ps_mode mode = want ? WMI_STA_PS_MODE_ENABLED : WMI_STA_PS_MODE_DISABLED;
        int r = ath11k_wmi_pdev_set_ps_mode(ar, arvif->vdev_id, mode);
        if (r) {
            lx_log(4, "ath11k: sta ps %s failed vdev=%u ret=%d",
                   want ? "enable" : "disable", arvif->vdev_id, r);
            last_ret = r;
        } else {
            arvif->ps = (bool)want;
            applied_sta_ps = want;
            lx_log(6, "ath11k: sta ps %s vdev=%u", want ? "enabled" : "disabled", arvif->vdev_id);
            static bool logged_wow_caps;
            const bool has_ka = test_bit(WMI_TLV_SERVICE_STA_KEEP_ALIVE, ar->ab->wmi_ab.svc_map);
            if (!logged_wow_caps) {
                logged_wow_caps = true;
                lx_log(6, "ath11k: fw sleep caps wow=%d arpns=%d gtk=%d ka=%d",
                       test_bit(WMI_TLV_SERVICE_WOW, ar->ab->wmi_ab.svc_map) ? 1 : 0,
                       test_bit(WMI_TLV_SERVICE_ARPNS_OFFLOAD, ar->ab->wmi_ab.svc_map) ? 1 : 0,
                       test_bit(WMI_TLV_SERVICE_GTK_OFFLOAD, ar->ab->wmi_ab.svc_map) ? 1 : 0,
                       has_ka ? 1 : 0);
            }
            if (has_ka) {
                struct wmi_sta_keepalive_arg ka = {0};
                ka.vdev_id = arvif->vdev_id;
                ka.enabled = 1;
                ka.method = WMI_STA_KEEPALIVE_METHOD_NULL_FRAME;
                ka.interval = want ? WMI_STA_KEEPALIVE_INTERVAL_DEFAULT
                                   : WMI_STA_KEEPALIVE_INTERVAL_DISABLE;
                int kr = ath11k_wmi_sta_keepalive(ar, &ka);
                if (kr) {
                    lx_log(4, "ath11k: sta keepalive %s failed vdev=%u ret=%d",
                           want ? "enable" : "disable", arvif->vdev_id, kr);
                } else {
                    lx_log(6, "ath11k: sta keepalive %s vdev=%u interval=%u",
                           want ? "enabled" : "disabled", arvif->vdev_id, ka.interval);
                }
            }
            /* Step 2A: Hardware Data Filter (drop noisy LAN multicast/non-ARP broadcast during screen-off) */
            if (want || applied_hw_filter) {
                const u32 filter_bm = want ? (WMI_HW_DATA_FILTER_DROP_NON_ARP_BC |
                                              WMI_HW_DATA_FILTER_DROP_NON_ICMPV6_MC) : 0u;
                int fr = ath11k_wmi_hw_data_filter_cmd(ar, arvif->vdev_id, filter_bm, want ? true : false);
                if (fr) {
                    lx_log(4, "ath11k: hw filter %s failed vdev=%u ret=%d",
                           want ? "enable" : "disable", arvif->vdev_id, fr);
                } else {
                    applied_hw_filter = (want != 0);
                    lx_log(6, "ath11k: hw filter %s vdev=%u bitmap=0x%x",
                           want ? "enabled" : "disabled", arvif->vdev_id, filter_bm);
                }
            }
            /* Step 2B: Firmware ARP Offload (QCA6490 answers ARP requests autonomously without waking AP) */
            if (test_bit(WMI_TLV_SERVICE_ARPNS_OFFLOAD, ar->ab->wmi_ab.svc_map)) {
                if (want) {
                    if (host_ipv4_valid) {
                        memset(&arvif->arp_ns_offload, 0, sizeof(arvif->arp_ns_offload));
                        memcpy(arvif->arp_ns_offload.ipv4_addr[0], host_ipv4, 4);
                        arvif->arp_ns_offload.ipv4_count = 1;
                        memcpy(arvif->arp_ns_offload.mac_addr, ar->mac_addr, ETH_ALEN);
                        int ar_ret = ath11k_wmi_arp_ns_offload(ar, arvif, true);
                        if (ar_ret) {
                            lx_log(4, "ath11k: arp offload enable failed vdev=%u ret=%d",
                                   arvif->vdev_id, ar_ret);
                        } else {
                            applied_arp_offload = true;
                            lx_log(6, "ath11k: arp offload enabled vdev=%u ip=%u.%u.%u.%u",
                                   arvif->vdev_id, host_ipv4[0], host_ipv4[1], host_ipv4[2], host_ipv4[3]);
                        }
                    }
                } else if (applied_arp_offload) {
                    int ar_ret = ath11k_wmi_arp_ns_offload(ar, arvif, false);
                    applied_arp_offload = false;
                    if (ar_ret) {
                        lx_log(4, "ath11k: arp offload disable failed vdev=%u ret=%d",
                               arvif->vdev_id, ar_ret);
                    } else {
                        lx_log(6, "ath11k: arp offload disabled vdev=%u", arvif->vdev_id);
                    }
                }
            }
        }
    }
    mutex_unlock(&ar->conf_mutex);
    if (!any_assoc) applied_sta_ps = -1;
    return last_ret;
}

void nw_wifi_stop(void)
{
    if (!running) return;
    running = 0; pong_ath11k_pci_exit(); nw_qrtr_mhi_unregister(); nw_wifi_buffer_pool_configure(0);
}

/* Optional extended diagnostic counters are not part of the station path.
 * Their absence is recorded rather than reporting firmware statistics that
 * were never requested or received. */
void nw_wifi_htt_stats(int type) { lx_log(7, "ath11k: optional HTT counter type %d not requested", type); }
void nw_wifi_rx_state(char *out, int n)
{
    if (n <= 0) return;
    struct ieee80211_hw *hw = nw_wifi_hw();
    if (!hw || !hw->priv) { snprintf(out, n, "RX frames=%u", nw_wifi_stats.frames); return; }
    struct ath11k *ar = hw->priv;
    struct ath11k_base *ab = ar->ab;
    u32 reo_err = 0;
    for (int i = 0; i < DP_REO_DST_RING_MAX; ++i) reo_err += ab->soc_stats.hal_reo_error[i];
    snprintf(out, n, "frames=%u err_ring=%u inv_rbm=%u hal_reo=%u",
             nw_wifi_stats.frames, ab->soc_stats.err_ring_pkts, ab->soc_stats.invalid_rbm, reo_err);
}
void nw_wifi_ring_state(char *out, int n)
{
    if (n <= 0) return;
    struct ieee80211_hw *hw = nw_wifi_hw();
    if (!hw || !hw->priv) { snprintf(out, n, "ath11k ring snapshot unavailable"); return; }
    struct ath11k *ar = hw->priv;
    snprintf(out, n, "tx_pending=%d", atomic_read(&ar->dp.num_tx_pending));
}
void nw_wifi_tx_reasons(char *out, int n)
{
    if (n <= 0) return;
    struct ieee80211_hw *hw = nw_wifi_hw();
    if (!hw || !hw->priv) { snprintf(out, n, "ath11k tx reason snapshot unavailable"); return; }
    struct ath11k *ar = hw->priv;
    struct ath11k_base *ab = ar->ab;
    snprintf(out, n, "tx_pend=%d desc_na=%u/%u/%u misc_fail=%d",
             atomic_read(&ar->dp.num_tx_pending),
             ab->soc_stats.tx_err.desc_na[0], ab->soc_stats.tx_err.desc_na[1], ab->soc_stats.tx_err.desc_na[2],
             atomic_read(&ab->soc_stats.tx_err.misc_fail));
}

static void says(int level, const char *format, va_list args)
{
    char line[256]; vsnprintf(line, sizeof line, format, args);
    lx_log(level, "ath11k: %s", line);
}
void ath11k_info(struct ath11k_base *ab, const char *format, ...)
{ (void)ab; va_list a; va_start(a, format); says(6, format, a); va_end(a); }
void ath11k_warn(struct ath11k_base *ab, const char *format, ...)
{ (void)ab; va_list a; va_start(a, format); says(4, format, a); va_end(a); }
void ath11k_err(struct ath11k_base *ab, const char *format, ...)
{ (void)ab; va_list a; va_start(a, format); says(3, format, a); va_end(a); }

/* The framework's supported channels come from firmware/regulatory state. */
unsigned nw_wifi_channel_list(unsigned *out, unsigned capacity)
{
 struct ieee80211_hw *hw=nw_wifi_hw();unsigned n=0;
 if (!hw || !out) return 0;
 for (unsigned b=0;b<NUM_NL80211_BANDS;b++) {
  // Match the shared station scan policy and the Apple80211 channel codec,
  // which currently publishes only 2.4/5 GHz channels on this board.
  if(b==NL80211_BAND_6GHZ)continue;
  struct ieee80211_supported_band *band=hw->wiphy->bands[b];if(!band)continue;
  for (unsigned i=0;i<band->n_channels && n<capacity;i++) {
   const struct ieee80211_channel *c=&band->channels[i];
   if (!(c->flags & IEEE80211_CHAN_DISABLED)) out[n++]=c->center_freq;
  }
 }
 return n;
}

__attribute__((weak)) int nw_wifi_scan_frequencies(const uint8_t *ssid, size_t len, const uint32_t *mhz, size_t count)
{
    (void)mhz; (void)count;
    return nw_wifi_scan(ssid, len);
}

__attribute__((weak)) void nw_wifi_power(int enabled)
{
    (void)enabled;
}

__attribute__((weak)) int nw_wifi_tx_packet(void *context, size_t length, nw_packet_reader reader, void (*release)(void *))
{
    if (!context || !reader || !length || length > 2048) {
        if (release && context) release(context);
        return -EINVAL;
    }
    uint8_t buf[2048];
    if (reader(context, 0, buf, length) != 0) {
        if (release) release(context);
        return -EIO;
    }
    int r = nw_wifi_tx(buf, length);
    if (release) release(context);
    return r;
}
