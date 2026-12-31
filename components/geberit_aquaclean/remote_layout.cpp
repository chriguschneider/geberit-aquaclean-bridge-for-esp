// Learning the GATT layout and the Device Information of the real remote control.
// The handles below are those of the Sela's remote control; other models (Mera, Tuma) place the same
// characteristics elsewhere. The bridge reads the declarations once after pairing, finds the characteristics
// by UUID and stores the result. Reading by type needs no service discovery, which takes ~8 s on the remote.
#include "remote_link.h"

#ifdef USE_ESP32

#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::geberit_aquaclean {

static const char *const TAG = "geberit_aquaclean.layout";

static const uint16_t SELA_HANDLES[RA_COUNT] = {0x001d, 0x001e, 0x0021, 0x0022, 0x0024, 0x0026,
                                                0x0028, 0x002a, 0x0038, 0x003a, 0x003c};
static const uint16_t DIS_UUIDS[7] = {0x2A29, 0x2A24, 0x2A25, 0x2A27, 0x2A26, 0x2A28, 0x2A23};
static const uint8_t DIS_FIRMWARE = 4;

// First four bytes on air of the characteristic UUIDs (complete ones in toilet_side.cpp), 0 = descriptor
struct AttrUuid {
  RemoteAttr attr;
  RemoteAttr cccd;  // RA_COUNT = none
  uint8_t head[4];
};
static const AttrUuid ATTR_UUIDS[] = {
    {RA_BUTTONS, RA_CCCD_BUTTONS, {0x5a, 0x4d, 0x40, 0x6b}}, {RA_NOTIFY2, RA_CCCD_NOTIFY2, {0x25, 0xdc, 0xdf, 0xd2}},
    {RA_SCREEN, RA_COUNT, {0x86, 0x77, 0x10, 0xfb}},         {RA_26, RA_COUNT, {0x71, 0x52, 0xf4, 0xa9}},
    {RA_28, RA_COUNT, {0x46, 0x4e, 0xad, 0x99}},             {RA_STATUS, RA_COUNT, {0x0e, 0x06, 0x9b, 0x0a}},
    {RA_38, RA_COUNT, {0x1d, 0xb5, 0x12, 0xc1}},
};
// These two differ only in one byte in the middle
static const uint8_t UUID_3X_HEAD[4] = {0x02, 0x00, 0x13, 0xac};

static const uint32_t PROBE_TIMEOUT = 4000;

void RemoteLink::layout_setup_() {
  this->layout_pref_ = global_preferences->make_preference<RemoteLayout>(fnv1_hash("geberit_aquaclean_layout"));
  this->identity_pref_ = global_preferences->make_preference<bool>(fnv1_hash("geberit_aquaclean_identity"));
  this->layout_known_ = this->has_remote_() && this->layout_pref_.load(&this->layout_);
  if (this->layout_known_) {
    ESP_LOGI(TAG, "Layout of the remote control loaded, buttons 0x%04x", this->handle_(RA_BUTTONS));
  } else {
    this->layout_ = {};
    memcpy(this->layout_.handles, SELA_HANDLES, sizeof(SELA_HANDLES));
  }
  bool own = false;
  this->own_identity_ = this->layout_known_ && this->identity_pref_.load(&own) && own;
}

void RemoteLink::layout_loop_(uint32_t now) {
  if (this->probe_at_ == 0 || !this->gatt_open_ || !this->encrypted_) return;
  if (this->probe_busy_since_ != 0) {
    if (now - this->probe_busy_since_ < PROBE_TIMEOUT) return;
    ESP_LOGW(TAG, "No answer from the remote control, trying again");
    this->probe_busy_since_ = 0;
  }
  if (static_cast<int32_t>(now - this->probe_at_) < 0) return;
  esp_bt_uuid_t u{};
  u.len = ESP_UUID_LEN_16;
  u.uuid.uuid16 = this->probe_phase_ == 0   ? DIS_UUIDS[this->probe_index_]
                  : this->probe_phase_ == 1 ? ESP_GATT_UUID_CHAR_DECLARE
                                            : ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
  const uint16_t start = this->probe_phase_ == 0 ? 1 : this->probe_cursor_;
  this->probe_busy_since_ = now | 1;
  esp_err_t err =
      esp_ble_gattc_read_by_type(this->gattc_if_, this->conn_id_, start, 0xFFFF, &u, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Read by type 0x%04x not sent: %d", u.uuid.uuid16, err);
    this->probe_busy_since_ = 0;
    this->probe_at_ = now + 500;
  }
}

bool RemoteLink::layout_read_event_(esp_ble_gattc_cb_param_t *param) {
  if (this->probe_busy_since_ == 0) return false;
  this->probe_busy_since_ = 0;
  this->last_activity_ = millis();
  const bool ok = param->read.status == ESP_GATT_OK && param->read.value_len > 0;
  const uint8_t *v = param->read.value;
  const uint16_t len = ok ? param->read.value_len : 0;
  const uint16_t h = param->read.handle;

  if (this->probe_phase_ == 0) {
    const uint8_t i = this->probe_index_;
    const uint8_t n = len > sizeof(this->probe_.dis[i]) ? sizeof(this->probe_.dis[i]) : len;
    this->probe_.dis_len[i] = n;
    if (n > 0) memcpy(this->probe_.dis[i], v, n);
    std::string text;
    for (uint8_t k = 0; k < n; k++) text += (v[k] >= 0x20 && v[k] < 0x7f) ? static_cast<char>(v[k]) : '.';
    // The serial number and the system id identify the device: not in the log
    const bool personal = DIS_UUIDS[i] == 0x2A25 || DIS_UUIDS[i] == 0x2A23;
    ESP_LOGI(TAG, "Remote control 0x%04x at 0x%04x: status 0x%02x, %u bytes '%s'", DIS_UUIDS[i], h,
             param->read.status, len, personal ? "(hidden)" : text.c_str());
    if (i == DIS_FIRMWARE && n > 0 && this->firmware_sensor_ != nullptr) this->firmware_sensor_->publish_state(text);
    if (++this->probe_index_ >= 7) {
      this->probe_phase_ = 1;
      this->probe_cursor_ = 1;
    }
    return true;
  }

  if (!ok) {
    // 0x0a attribute not found = end of the list
    if (param->read.status != ESP_GATT_NOT_FOUND && ++this->probe_errors_ < 5) {
      ESP_LOGW(TAG, "Read from 0x%04x failed: status 0x%02x", this->probe_cursor_, param->read.status);
      return true;
    }
    if (this->probe_phase_ == 1) {
      this->probe_phase_ = 2;
      this->probe_cursor_ = 1;
    } else {
      this->layout_finish_();
    }
    return true;
  }

  if (this->probe_phase_ == 2) {
    ESP_LOGI(TAG, "Remote control descriptor 0x2902 at 0x%04x", h);
    if (this->probe_cccd_count_ < 12) this->probe_cccd_[this->probe_cccd_count_++] = h;
  } else if (len >= 5) {
    const uint16_t value_handle = v[1] | (v[2] << 8);
    std::string uuid;
    char b[4];
    for (uint16_t k = 3; k < len; k++) {
      snprintf(b, sizeof(b), "%02x", v[k]);
      uuid += b;
    }
    ESP_LOGI(TAG, "Remote control characteristic at 0x%04x, value 0x%04x, properties 0x%02x, uuid %s", h, value_handle,
             v[0], uuid.c_str());
    if (len >= 19) {
      for (const auto &a : ATTR_UUIDS) {
        if (memcmp(v + 3, a.head, 4) == 0) this->probe_.handles[a.attr] = value_handle;
      }
      if (memcmp(v + 3, UUID_3X_HEAD, 4) == 0) {
        if (v[3 + 12] == 0x4c) this->probe_.handles[RA_3A] = value_handle;
        if (v[3 + 12] == 0x64) this->probe_.handles[RA_3C] = value_handle;
      }
    }
  }
  if (h >= 0xFFFE || h < this->probe_cursor_) {
    this->layout_finish_();
    return true;
  }
  this->probe_cursor_ = h + 1;
  return true;
}

void RemoteLink::layout_finish_() {
  this->probe_at_ = 0;
  for (const auto &a : ATTR_UUIDS) {
    if (a.cccd == RA_COUNT || this->probe_.handles[a.attr] == 0) continue;
    for (uint8_t i = 0; i < this->probe_cccd_count_; i++) {
      if (this->probe_cccd_[i] > this->probe_.handles[a.attr]) {
        this->probe_.handles[a.cccd] = this->probe_cccd_[i];
        break;
      }
    }
  }
  const bool usable = this->probe_.handles[RA_BUTTONS] != 0 && this->probe_.handles[RA_CCCD_BUTTONS] != 0;
  ESP_LOGI(TAG, "Layout learned (%s): buttons 0x%04x/0x%04x, second 0x%04x/0x%04x, screen 0x%04x, status 0x%04x",
           usable ? "usable" : "buttons not found", this->probe_.handles[RA_BUTTONS],
           this->probe_.handles[RA_CCCD_BUTTONS], this->probe_.handles[RA_NOTIFY2],
           this->probe_.handles[RA_CCCD_NOTIFY2], this->probe_.handles[RA_SCREEN], this->probe_.handles[RA_STATUS]);
  if (!usable) memcpy(this->probe_.handles, SELA_HANDLES, sizeof(SELA_HANDLES));
  const bool changed = memcmp(this->probe_.handles, this->layout_.handles, sizeof(SELA_HANDLES)) != 0;
  this->layout_ = this->probe_;
  this->layout_known_ = true;
  this->layout_pref_.save(&this->layout_);
  global_preferences->sync();
  this->probe_ = {};
  this->probe_phase_ = this->probe_index_ = this->probe_errors_ = this->probe_cccd_count_ = 0;
  this->probe_cursor_ = 1;
  if (!changed) return;
  esp_ble_gattc_register_for_notify(this->gattc_if_, this->remote_bda_, this->handle_(RA_BUTTONS));
  if (this->handle_(RA_NOTIFY2) != 0)
    esp_ble_gattc_register_for_notify(this->gattc_if_, this->remote_bda_, this->handle_(RA_NOTIFY2));
  this->buttons_cccd_written_ = false;
  this->write_cccd_(this->handle_(RA_CCCD_BUTTONS));
  if (this->handle_(RA_CCCD_NOTIFY2) != 0) this->cccd2_due_ = millis() + 600;
}

}  // namespace esphome::geberit_aquaclean

#endif
