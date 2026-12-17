#!/bin/sh
# oem-aa-mod installer/uninstaller for Mazda CMU
# created by Bijan
# https://github.com/VitaliyKurokhtin/oem-aa-mod
#
# By default a single install patches BOTH. run-aa.sh and run-carplay.sh invoke
# this script with a mode argument to install/uninstall only one integration:
#   * Android Auto  -> jciAAPA (libpatch-blmjciaapa.so) + jcinavi (libpatch-svcjcinavi.so)
#   * CarPlay HUD   -> jciCARPLAY (libpatch-blmjcicarplay.so)
# Each service is patched INDEPENDENTLY and WCP-safely (see patch_service): on
# Wireless-CarPlay units the OEM service manager MERGES a service's stanza from
# sm.conf + sm_WCP.conf, so injecting LD_PRELOAD into both yields a duplicate
# environ_var and crash-loops that service. We therefore patch exactly ONE conf
# per service, sanity-check the edit, and set reset_board="no" so a shim fault
# restarts only that service instead of rebooting the whole unit.

export PATH="/usr/sbin:/sbin:/usr/bin:/bin:${PATH}"
hwclock --hctosys

echo 1 > /sys/class/gpio/Watchdog\ Disable/value
mount -o rw,remount /

MYDIR=$(dirname "$(readlink -f "$0")")
mount -o rw,remount ${MYDIR}

mkdir -p "${MYDIR}/logs"

MOD_DIR="/data_persist/oem-aa-mod"
MODE="${1:-}"

# run.sh is the interactive entry point. The feature-specific wrappers pass a
# mode argument and therefore skip these mode-selection dialogs.
if [ -z "$MODE" ]
then
  /jci/tools/jci-dialog --question \
    --title="oem-aa-mod - Main Menu" \
    --text="What would you like to do?\n• Install Mod: Install or manage HUD mod\n• SSH / Get Log: Copy debug logs or open SSH" \
    --ok-label="Install Mod" \
    --cancel-label="SSH / Get Log"
  ACTION_CHOICE=$?

  if [ "$ACTION_CHOICE" -ne 0 ]
  then
    /jci/tools/jci-dialog --question \
      --title="oem-aa-mod - Tools" \
      --text="Choose a diagnostic tool:\n• Get Log: Copy BLE/HUD logs to USB (fast)\n• Enable SSH: Open Wi-Fi SSH root access + logs" \
      --ok-label="Get Log" \
      --cancel-label="Enable SSH"
    TOOL_CHOICE=$?

    if [ "$TOOL_CHOICE" -eq 0 ]
    then
      MODE="getlog"
    else
      MODE="ssh"
    fi
  else
    /jci/tools/jci-dialog --question \
      --title="oem-aa-mod - Select mode" \
      --text="Which integrations would you like to manage?" \
      --ok-label="Both" \
      --cancel-label="Choose one"
    MODE_CHOICE=$?

    if [ "$MODE_CHOICE" -eq 0 ]
    then
      MODE="both"
    else
      /jci/tools/jci-dialog --question \
        --title="oem-aa-mod - Select mode" \
        --text="Which integration would you like to manage?" \
        --ok-label="Android Auto" \
        --cancel-label="CarPlay"
      MODE_CHOICE=$?

      if [ "$MODE_CHOICE" -eq 0 ]
      then
        MODE="aa"
      else
        MODE="carplay"
      fi
    fi
  fi
fi

case "$MODE" in
  getlog)
    MODE_LABEL="Get Log"
    LOG_SUFFIX="-getlog"
    ;;
  ssh)
    MODE_LABEL="Enable SSH"
    LOG_SUFFIX="-ssh"
    ;;
  both)
    MODE_LABEL="Android Auto + CarPlay"
    LOG_SUFFIX=""
    ;;
  aa)
    MODE_LABEL="Android Auto"
    LOG_SUFFIX="-aa"
    ;;
  carplay)
    MODE_LABEL="CarPlay"
    LOG_SUFFIX="-carplay"
    ;;
  *)
    echo "Usage: $0 [both|aa|carplay|ssh|getlog]" >&2
    exit 2
    ;;
esac

# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

includes_aa() {
  [ "$MODE" = "both" ] || [ "$MODE" = "aa" ]
}

includes_carplay() {
  [ "$MODE" = "both" ] || [ "$MODE" = "carplay" ]
}

# back up a file to <file>.orig exactly once (pristine pre-install copy)
bak_orig() {
  f="$1"
  if [ ! -e "${f}.orig" ]; then
    cp -a "$f" "${f}.orig"
    echo "  backup -> ${f}.orig"
  fi
}

# safe_replace <new-content-file> <dest>
# Replace <dest> without ever leaving it truncated: write a sibling temp copy (same
# mode/owner), flush, then rename (atomic). A plain `cp new dest` cut short by a power
# loss would leave a broken sm.conf = unit that no longer boots. Refuses an empty source
# so a failed pipeline can never blank a boot config.
safe_replace() {
  src="$1"; dst="$2"
  if [ ! -s "$src" ]; then
    echo "  refusing to replace ${dst}: new content is empty"
    return 1
  fi
  if cp -a "$dst" "${dst}.oaam.tmp" && cat "$src" > "${dst}.oaam.tmp" &&
     sync && mv "${dst}.oaam.tmp" "$dst"; then
    return 0
  fi
  rm -f "${dst}.oaam.tmp"
  return 1
}

# strip_carplay_ldpath <conf>
# Remove the LD_LIBRARY_PATH line this installer adds, but only inside the jciCARPLAY
# <service> stanza. A file-wide grep would also delete that same line from any other
# service that ships it in the stock config.
strip_carplay_ldpath() {
  c="$1"
  awk '
    index($0, "name=\"jciCARPLAY\"") && /<service/ { inside = 1 }
    inside && /LD_LIBRARY_PATH/ && /jci\/lib:\/usr\/lib/ && !done { done = 1; next }
    { print }
    inside && /<\/service>/ { inside = 0 }
  ' "$c" > /tmp/oaam.clean && safe_replace /tmp/oaam.clean "$c"
  rm -f /tmp/oaam.clean
}

# patch_service <service-name> <preload-so-abs-path> [extra_environ_line]
# Injects LD_PRELOAD (+ an optional extra environ_var) into the stanza named
# <service-name>, in exactly ONE sm config, idempotently and safely.
patch_service() {
  svc="$1"; so="$2"; extra="$3"
  token=$(basename "$so")
  # Never point LD_PRELOAD at a library that is not there (e.g. a failed copy above).
  if [ ! -f "$so" ]; then
    echo "  ${svc}: ${so} missing, not patching sm config"
    return 0
  fi
  preload_line="            <environ_var env_name=\"LD_PRELOAD\" env_value=\"${so}\"/>"

  # which confs actually define this service?
  present=""
  for c in /jci/sm/sm.conf /jci/sm/sm_WCP.conf; do
    [ -f "$c" ] && grep -q "name=\"${svc}\"" "$c" && present="${present} ${c}"
  done
  if [ -z "$present" ]; then
    echo "  ${svc}: no stanza in any sm config, skipping"
    return 0
  fi

  # pick exactly one target: prefer sm_WCP.conf when present (it is the active
  # boot config on WCP units and its stanza is what actually launches).
  target=""
  for c in $present; do
    case "$c" in */sm_WCP.conf) target="$c" ;; esac
  done
  [ -z "$target" ] && target=$(echo $present | awk '{print $1}')
  echo "  ${svc}: patching ${target}"

  # strip any stale inject THIS service left in the non-target conf(s), so the
  # merge can never produce a duplicate environ_var.
  for c in $present; do
    [ "$c" = "$target" ] && continue
    if grep -q "$token" "$c"; then
      bak_orig "$c"
      grep -v "$token" "$c" > /tmp/oaam.clean && safe_replace /tmp/oaam.clean "$c"
      rm -f /tmp/oaam.clean
      echo "  ${svc}: removed stale ${token} from ${c}"
    fi
  done

  bak_orig "$target"

  if grep -q "$token" "$target"; then
    echo "  ${svc}: already patched in ${target}, skipping insert"
  else
    awk -v anchor="name=\"${svc}\"" -v pl="$preload_line" -v ex="$extra" '
      index($0, anchor) { print; print pl; if (ex != "") print ex; next } 1
    ' "$target" > /tmp/oaam.new
    old=$(wc -l < "$target"); new=$(wc -l < /tmp/oaam.new)
    exp=$((old + 1)); [ -n "$extra" ] && exp=$((old + 2))
    if [ "$new" -eq "$exp" ] && grep -q "$token" /tmp/oaam.new &&
       safe_replace /tmp/oaam.new "$target"; then
      echo "  ${svc}: inserted LD_PRELOAD (${old}->${new} lines)"
    else
      echo "  ${svc}: SANITY FAILED (${old}->${new}, expected ${exp}), left untouched"
    fi
    rm -f /tmp/oaam.new
  fi

  # a shim fault restarts just this service, not the whole unit
  sed -i "/name=\"${svc}\"/ s/reset_board=\"yes\"/reset_board=\"no\"/" "$target"
}

# unpatch_service <service-name> <preload-so-basename>
# Removes our injected LD_PRELOAD/LD_LIBRARY_PATH lines for this service's .so
# from every sm config (used only when a .orig restore isn't available).
unpatch_service() {
  token="$2"
  for c in /jci/sm/sm.conf /jci/sm/sm_WCP.conf; do
    [ -f "$c" ] || continue
    if grep -q "$token" "$c"; then
      grep -v "$token" "$c" > /tmp/oaam.clean && safe_replace /tmp/oaam.clean "$c"
      rm -f /tmp/oaam.clean
      echo "  removed ${token} lines from ${c}"
    fi
  done
}

# restore <file> from <file>.orig if the backup exists
restore_orig() {
  f="$1"
  if [ -e "${f}.orig" ]; then
    cp -a "${f}.orig" "$f"
    rm -f "${f}.orig"
    echo "  restored ${f} from backup"
    return 0
  fi
  return 1
}

# patch_ble_sm_file <sm-conf-path>
# Idempotently inserts vmhud_ble_before_bds, adds its dependency to bds, and
# inserts vmhud_ble_receiver after bds. Validates balanced <service> tags and
# exact single bds/stage_3 declarations before replacing.
patch_ble_sm_file() {
  c="$1"
  [ -f "$c" ] || return 0
  bak_orig "$c"
  awk '
    BEGIN {
      in_cmt = 0; in_ble = 0; in_bds = 0; bds_cnt = 0; st3_cnt = 0; svc_depth = 0; err = 0;
    }
    {
      raw = $0;
      s = raw;
      if (in_cmt) {
        if (index(s, "-->")) { in_cmt = 0; sub(/^.*-->/, "", s); }
        else { print raw; next; }
      }
      while (index(s, "<!--")) {
        pre = substr(s, 1, index(s, "<!--") - 1);
        rest = substr(s, index(s, "<!--") + 4);
        if (index(rest, "-->")) {
          sub(/^.*-->/, "", rest);
          s = pre rest;
        } else {
          in_cmt = 1;
          s = pre;
          break;
        }
      }
      if (s ~ /<service[[:space:]>]/) {
        if (index(s, "name=\"vmhud_ble_before_bds\"") || index(s, "name=\"vmhud_ble_receiver\"")) {
          in_ble = 1;
          if (s ~ /\/>[[:space:]]*$/) in_ble = 0;
          next;
        }
        if (s !~ /\/>[[:space:]]*$/) svc_depth++;
        if (index(s, "name=\"stage_3\"")) st3_cnt++;
        if (index(s, "name=\"bds\"")) {
          bds_cnt++;
          in_bds = 1;
          print "        <service type=\"process\" name=\"vmhud_ble_before_bds\" path=\"/jci/scripts/vmhud-ble-before-bds.sh\" autorun=\"yes\" user_account=\"root\" reset_board=\"no\" retry_count=\"0\" args=\"\" ready_flag=\"/tmp/vmhud_ble_before_bds.ready\" exit_allowed=\"yes\" started_after_exit_allowed=\"yes\">";
          print "            <dependency type=\"service\" value=\"stage_3\"/>";
          print "        </service>";
        }
        print raw;
        next;
      }
      if (in_ble) {
        if (s ~ /<\/service[[:space:]]*>/) in_ble = 0;
        next;
      }
      if (in_bds && s ~ /<dependency[[:space:]].*value="vmhud_ble_before_bds"/) {
        next;
      }
      if (s ~ /<\/service[[:space:]]*>/) {
        svc_depth--;
        if (svc_depth < 0) err = 1;
        if (in_bds) {
          print "            <dependency type=\"service\" value=\"vmhud_ble_before_bds\"/>";
          print raw;
          print "        <service type=\"process\" name=\"vmhud_ble_receiver\" path=\"/jci/scripts/vmhud-ble-start.sh\" autorun=\"yes\" user_account=\"root\" reset_board=\"no\" retry_count=\"0\" args=\"\" exit_allowed=\"yes\">";
          print "            <dependency type=\"service\" value=\"bds\"/>";
          print "        </service>";
          in_bds = 0;
          next;
        }
      }
      print raw;
    }
    END {
      if (err || in_cmt || in_ble || in_bds || svc_depth != 0 || bds_cnt != 1 || st3_cnt != 1) exit 1;
    }
  ' "$c" > /tmp/oaam.ble.new &&
  grep -q 'name="vmhud_ble_before_bds"' /tmp/oaam.ble.new &&
  grep -q 'name="vmhud_ble_receiver"' /tmp/oaam.ble.new &&
  safe_replace /tmp/oaam.ble.new "$c"
  rc=$?
  rm -f /tmp/oaam.ble.new
  return $rc
}

# unpatch_ble_sm_file <sm-conf-path>
unpatch_ble_sm_file() {
  c="$1"
  [ -f "$c" ] || return 0
  if ! grep -q "vmhud_ble_" "$c"; then
    return 0
  fi
  awk '
    BEGIN { in_ble = 0; in_bds = 0; }
    /<service[[:space:]>]/ {
      if (index($0, "name=\"vmhud_ble_before_bds\"") || index($0, "name=\"vmhud_ble_receiver\"")) {
        in_ble = 1;
        if ($0 ~ /\/>[[:space:]]*$/) in_ble = 0;
        next;
      }
      if (index($0, "name=\"bds\"")) in_bds = 1;
    }
    in_ble {
      if (/<\/service[[:space:]]*>/) in_ble = 0;
      next;
    }
    in_bds && /<dependency[[:space:]].*value="vmhud_ble_before_bds"/ {
      next;
    }
    /<\/service[[:space:]]*>/ {
      if (in_bds) in_bds = 0;
    }
    { print }
  ' "$c" > /tmp/oaam.ble.clean && safe_replace /tmp/oaam.ble.clean "$c"
  rm -f /tmp/oaam.ble.clean
}

# check_bds_uart_ok — verifies stock /jci/bds/BdsConfiguration.xml (or active RAM mux bind)
check_bds_uart_ok() {
  bds="/jci/bds/BdsConfiguration.xml"
  [ -f "$bds" ] || return 1
  if awk '$2 == "/jci/bds" || $2 == "/jci/bds/BdsConfiguration.xml" { hit=1 } END { exit !hit }' /proc/mounts 2>/dev/null; then
    [ -f /tmp/vmhud-ble/waa-coexist.ready ] && cmp -s "$bds" /tmp/vmhud-ble/BdsConfiguration.xml
    return $?
  fi
  grep -Eq '<transport[[:space:]].*transportType="UART".*initialBaudRate="115200"' "$bds" &&
    grep -Fq 'serPort="/dev/ttymxc3"' "$bds" &&
    grep -Fq 'phyport="/dev/ttymxc3"' "$bds"
}

collect_diag_logs() {
  DIAG_DIR="${MYDIR}/logs/diag"
  mkdir -p "${DIAG_DIR}"
  cp -f /tmp/carplay_bridge.log "${DIAG_DIR}/carplay_bridge.log" 2>/dev/null || true
  cp -f /tmp/vmhud_bled_daemon.log "${DIAG_DIR}/vmhud_bled_daemon.log" 2>/dev/null || true
  cp -f /tmp/vmhud_bled_daemon.prev.log "${DIAG_DIR}/vmhud_bled_daemon.prev.log" 2>/dev/null || true
  cp -f /tmp/vmhud_bled.log "${DIAG_DIR}/vmhud_bled.log" 2>/dev/null || true
  cp -f /tmp/vmhud-ble/boot.log "${DIAG_DIR}/vmhud_ble_boot.log" 2>/dev/null || true
  cp -f /tmp/vmhud-ble/mux.log "${DIAG_DIR}/vmhud_ble_mux.log" 2>/dev/null || true
  cp -f /tmp/vmhud-ble/shim.json "${DIAG_DIR}/vmhud_ble_shim.json" 2>/dev/null || true
  dmesg 2>/dev/null | tail -n 150 > "${DIAG_DIR}/dmesg.log" 2>/dev/null || true
  tail -n 400 /var/log/messages /tmp/messages 2>/dev/null > "${DIAG_DIR}/cmu_messages.log" 2>/dev/null || true
  {
    echo "=== DATE ==="; date
    echo "=== PS ==="; ps w | grep -E "jciCARPLAY|splim_seriald|vmhud_bled|tpmsbt|bds|jciAAPA|jcinavi|aap_service"
    echo "=== VMHUD-BLE ==="
    ls -la /data_persist/vmhud-ble /tmp/vmhud-ble 2>/dev/null
    echo "boot_strikes=$(cat /data_persist/vmhud-ble/boot_strikes 2>/dev/null)"
    echo "bds_mount=$(grep BdsConfiguration /proc/mounts 2>/dev/null)"
    echo "shim.json: $(cat /tmp/vmhud-ble/shim.json 2>/dev/null)"
    echo "=== LIBS ==="; ls -la "${MOD_DIR}/" 2>/dev/null
    echo "=== CONF ==="; cat "${MOD_DIR}/libpatch-carplay.conf" 2>/dev/null; echo "---"; cat "${MOD_DIR}/libpatch.conf" 2>/dev/null
    echo "=== /tmp STATE ==="
    for f in /tmp/vmnav /tmp/splim /tmp/splim_over /tmp/vmnextsplim; do
      echo "--- $f ---"
      ls -la "$f" 2>/dev/null
      cat "$f" 2>/dev/null; echo ""
    done
    echo "=== SYSLOG (libpatch) ==="
    grep -i "libpatch" /var/log/messages /tmp/messages 2>/dev/null | tail -n 200
  } > "${DIAG_DIR}/cmu_nav_debug.txt" 2>&1
  sync
}

# --- Handle Get Log action directly (fast, no Wi-Fi/SSH changes) ---
if [ "$MODE" = "getlog" ]; then
  /jci/tools/jci-dialog --info --title="oem-aa-mod - Get Log" --text="Copying BLE & HUD logs to USB..." --no-cancel &
  collect_diag_logs
  killall -q jci-dialog 2>/dev/null
  /jci/tools/jci-dialog --info \
    --title="Logs Saved" \
    --text="Diagnostic logs saved to USB:\nlogs/diag/\n\nYou can safely remove the USB drive." \
    --no-cancel &
  sleep 8
  killall -q jci-dialog 2>/dev/null
  exit 0
fi

# --- Handle SSH action directly without asking Install/Uninstall ---
if [ "$MODE" = "ssh" ]; then
  exec > "${MYDIR}/logs/enable_ssh.log" 2>&1
  echo "=== oem-aa-mod Enable SSH start (session only) ==="

  # 1. Stop firewall and flush iptables to allow inbound traffic on wlan0, eth0, eth1
  if [ -f /jci/scripts/jci-fw.sh ]; then
    /jci/scripts/jci-fw.sh stop 2>/dev/null
  fi
  iptables -F 2>/dev/null
  iptables -X 2>/dev/null
  iptables -P INPUT ACCEPT 2>/dev/null
  iptables -P OUTPUT ACCEPT 2>/dev/null
  iptables -P FORWARD ACCEPT 2>/dev/null

  # 2. Check current Wi-Fi connection
  CUR_WLAN_IP=$(ifconfig wlan0 2>/dev/null | grep 'inet ' | awk '{print $2}' | sed -e 's/addr://')
  USE_AP=1
  TARGET_IP="192.168.53.1"

  if [ -n "$CUR_WLAN_IP" ] && [ "$CUR_WLAN_IP" != "192.168.53.1" ]; then
    # Car is already connected to an external Wi-Fi / mobile hotspot
    killall -q jci-dialog 2>/dev/null
    /jci/tools/jci-dialog --question \
      --title="SSH - Network Mode" \
      --text="Car is on Wi-Fi (${CUR_WLAN_IP}).\nSelect network mode for SSH:" \
      --ok-label="Keep Wi-Fi" \
      --cancel-label="Car AP (53.1)"
    NET_CHOICE=$?
    if [ "$NET_CHOICE" -eq 0 ]; then
      USE_AP=0
      TARGET_IP="$CUR_WLAN_IP"
    fi
  fi

  if [ "$USE_AP" -eq 1 ]; then
    # Clean up client Wi-Fi sessions and start native Mazda Wi-Fi AP
    killall -q wpa_supplicant 2>/dev/null
    rm -f /var/run/wpa_supplicant/wlan0 2>/dev/null
    killall -q hostapd udhcpd 2>/dev/null
    ifconfig wlan0 up 2>/dev/null
    sleep 1

    if [ -f /jci/scripts/jci-wifiap.sh ]; then
      /jci/scripts/jci-wifiap.sh start
    elif [ -f /jci/bin/jci-wifiap.sh ]; then
      /jci/bin/jci-wifiap.sh start
    fi
    sleep 2

    CMU_MAC=$(ifconfig wlan0 2>/dev/null | grep -i 'HWaddr' | awk '{print $5}')
    if [ -n "$CMU_MAC" ]; then
      SSID_TEXT="Connect laptop to Wi-Fi:\n• SSID: CMU-${CMU_MAC} (No pass)\n• IP: 192.168.53.1"
    else
      SSID_TEXT="Connect laptop to Wi-Fi:\n• SSID: CMU-* (No pass)\n• IP: 192.168.53.1"
    fi
  else
    SSID_TEXT="Connect laptop to same Wi-Fi!\n• Car IP: ${TARGET_IP}"
  fi

  # 3. Set credentials (/etc/passwd lives on /config-mfg, a separate ro mount on FW 74!)
  mount -o rw,remount / 2>/dev/null || true
  mount -o rw,remount /config-mfg 2>/dev/null || true
  if [ -x /usr/sbin/chpasswd ]; then
    echo "cmu:jci" | /usr/sbin/chpasswd || (echo jci; echo jci) | passwd cmu
    echo "root:mazda" | /usr/sbin/chpasswd 2>/dev/null || (echo mazda; echo mazda) | passwd root 2>/dev/null || true
  else
    (echo jci; echo jci) | passwd cmu
    (echo mazda; echo mazda) | passwd root 2>/dev/null || true
  fi
  mount -o ro,remount /config-mfg 2>/dev/null || true

  # 4. Restart sshd listening on both port 22 and port 36000 with password authentication
  killall -9 sshd 2>/dev/null
  sleep 0.5
  /usr/sbin/sshd -p 22 -p 36000 \
    -o PasswordAuthentication=yes \
    -o PermitRootLogin=yes \
    -o PermitEmptyPasswords=yes

  # 5. Snapshot runtime HUD/nav diagnostic logs to USB (logs/diag/)
  collect_diag_logs
  echo "=== oem-aa-mod Enable SSH complete ==="

  killall -q jci-dialog 2>/dev/null
  /jci/tools/jci-dialog --info \
    --title="SSH Enabled" \
    --text="SSH is active for this session only!\n${SSID_TEXT}\n• Port: 22 (or 36000)\n• user: root / pass: mazda\n• user: cmu  / pass: jci\n(SSH turns off on car restart)" \
    --no-cancel &
  sleep 20
  killall -q jci-dialog 2>/dev/null
  exit 0
fi

# --- Prompt user: Install or Uninstall ---
/jci/tools/jci-dialog --question \
  --title="oem-aa-mod - ${MODE_LABEL}" \
  --text="What would you like to do for ${MODE_LABEL}?" \
  --ok-label="Install" \
  --cancel-label="Uninstall"
CHOICE=$?

if [ $CHOICE -eq 0 ]
then
  # ============================================================
  # INSTALL
  # ============================================================
  HAS_CMU_BLE=0
  if [ -f "${MYDIR}/vmhud_bled" ] &&
     [ -f "${MYDIR}/tpmsbt" ] &&
     [ -f "${MYDIR}/vmhud_ble_before_bds.sh" ] &&
     [ -f "${MYDIR}/vmhud_ble_early.sh" ] &&
     [ -f "${MYDIR}/vmhud_ble_start.sh" ]; then
    HAS_CMU_BLE=1
  fi
  HAS_ESP32=0
  if [ -f "${MYDIR}/splim_seriald" ] && [ -f "${MYDIR}/splim_seriald_start.sh" ]; then
    HAS_ESP32=1
  fi

  BRIDGE_MODE="none"
  if includes_carplay; then
    if [ "$HAS_CMU_BLE" -eq 1 ] && [ "$HAS_ESP32" -eq 1 ]; then
      /jci/tools/jci-dialog --question \
        --title="oem-aa-mod - VietMap Bridge" \
        --text="Choose VietMap HUD bridge:\n• CMU BLE: Built-in Mazda Bluetooth (no ESP32)\n• ESP32 USB: External ESP32 via USB" \
        --ok-label="CMU BLE" \
        --cancel-label="ESP32 USB"
      if [ $? -eq 0 ]; then
        BRIDGE_MODE="cmu"
      else
        BRIDGE_MODE="esp32"
      fi
    elif [ "$HAS_CMU_BLE" -eq 1 ]; then
      BRIDGE_MODE="cmu"
    elif [ "$HAS_ESP32" -eq 1 ]; then
      BRIDGE_MODE="esp32"
    fi
  fi

  exec > "${MYDIR}/logs/install${LOG_SUFFIX}.log" 2>&1
  echo "=== oem-aa-mod ${MODE_LABEL} install start ==="
  echo "Selected VietMap bridge mode: ${BRIDGE_MODE}"

  /jci/tools/jci-dialog --info --title="oem-aa-mod - ${MODE_LABEL}" --text="Installing ${MODE_LABEL}...\nDo not remove USB drive." --no-cancel &

  # --- Install libraries -------------------------------------------------
  mkdir -p "$MOD_DIR"
  if includes_aa
  then
    for file in libpatch-blmjciaapa.so libpatch-svcjcinavi.so
    do
      cp "${MYDIR}/${file}" "${MOD_DIR}/" && echo "${file} has been copied"
    done
  fi
  if includes_carplay
  then
    cp "${MYDIR}/libpatch-blmjcicarplay.so" "${MOD_DIR}/" && echo "libpatch-blmjcicarplay.so has been copied"
    cp "${MYDIR}/resources/libpatch-carplay.conf" "${MOD_DIR}/" && echo "libpatch-carplay.conf has been copied"
  fi
  # Audio Off fallback (svcjcimmui) applies to both AA and CarPlay disconnect
  # paths; it reads fallback_audio_off from libpatch.conf.
  if [ -f "${MYDIR}/libpatch-svcjcimmui.so" ]; then
    cp "${MYDIR}/libpatch-svcjcimmui.so" "${MOD_DIR}/" && echo "libpatch-svcjcimmui.so has been copied"
  fi
  cp "${MYDIR}/resources/libpatch.conf" "${MOD_DIR}/" && echo "libpatch.conf has been copied"
  chmod 0644 "${MOD_DIR}"/libpatch-*.so

  install_splim_seriald() {
    if [ "$HAS_ESP32" -eq 1 ]; then
      cp "${MYDIR}/splim_seriald" "${MOD_DIR}/" && echo "splim_seriald has been copied"
      chmod 0755 "${MOD_DIR}/splim_seriald"
      cp "${MYDIR}/splim_seriald_start.sh" /data_persist/ && echo "splim_seriald_start.sh has been copied"
      chmod 0755 /data_persist/splim_seriald_start.sh
    fi
  }

  remove_vmhud_ble() {
    killall -q vmhud_bled 2>/dev/null || true
    for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf; do
      [ -f "$conf" ] && unpatch_ble_sm_file "$conf"
    done
    rm -rf /data_persist/vmhud-ble
    rm -f /jci/scripts/vmhud-ble-before-bds.sh /jci/scripts/vmhud-ble-start.sh
  }

  # --- Install VietMap bridge (user-selected CMU BLE or ESP32 USB) --------
  if includes_carplay; then
    if [ "$BRIDGE_MODE" = "cmu" ]; then
      if check_bds_uart_ok; then
        echo "--- installing on-CMU BLE bridge (vmhud-ble) ---"
        BLE_DIR="/data_persist/vmhud-ble"
        mkdir -p "$BLE_DIR"
        cp "${MYDIR}/tpmsbt" "${BLE_DIR}/tpmsbt"
        cp "${MYDIR}/vmhud_bled" "${BLE_DIR}/vmhud_bled"
        cp "${MYDIR}/vmhud_ble_early.sh" "${BLE_DIR}/early.sh"
        chmod 0755 "${BLE_DIR}/tpmsbt" "${BLE_DIR}/vmhud_bled"
        chmod 0644 "${BLE_DIR}/early.sh"
        printf '0\n' > "${BLE_DIR}/boot_strikes"
        : > "${BLE_DIR}/enable-auto"
        chmod 0644 "${BLE_DIR}/boot_strikes" "${BLE_DIR}/enable-auto"

        cp "${MYDIR}/vmhud_ble_before_bds.sh" /jci/scripts/vmhud-ble-before-bds.sh
        cp "${MYDIR}/vmhud_ble_start.sh" /jci/scripts/vmhud-ble-start.sh
        chmod 0755 /jci/scripts/vmhud-ble-before-bds.sh /jci/scripts/vmhud-ble-start.sh

        ble_sm_ok=1
        for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf; do
          [ -f "$conf" ] || continue
          if patch_ble_sm_file "$conf"; then
            echo "  vmhud-ble: patched ${conf}"
          else
            echo "  WARNING: failed to patch ${conf} for vmhud-ble; disabling enable-auto"
            ble_sm_ok=0
          fi
        done
        if [ "$ble_sm_ok" -eq 0 ]; then
          remove_vmhud_ble
          install_splim_seriald
        else
          # Disable splim_seriald startup hook so both writers never compete for /tmp/splim.
          killall -q splim_seriald 2>/dev/null || true
          rm -f /data_persist/splim_seriald_start.sh "${MOD_DIR}/splim_seriald"
          echo "  vmhud-ble installed (boot_strikes=0)"
        fi
      else
        echo "WARNING: BdsConfiguration.xml unsupported for vmhud-ble; skipping on-CMU BLE"
        remove_vmhud_ble
        install_splim_seriald
      fi
    elif [ "$BRIDGE_MODE" = "esp32" ]; then
      echo "--- installing ESP32 USB bridge (splim_seriald) ---"
      remove_vmhud_ble
      install_splim_seriald
    else
      echo "splim_seriald / vmhud_bled not in payload, skipping"
    fi
  fi

  # --- Patch each service independently (WCP-safe) -----------------------
  if includes_aa
  then
    echo "--- patching Android Auto ---"
    patch_service jciAAPA "${MOD_DIR}/libpatch-blmjciaapa.so"
    patch_service jcinavi "${MOD_DIR}/libpatch-svcjcinavi.so"
  fi

  if includes_carplay
  then
    echo "--- patching CarPlay ---"
    patch_service jciCARPLAY "${MOD_DIR}/libpatch-blmjcicarplay.so" \
      '            <environ_var env_name="LD_LIBRARY_PATH" env_value="/jci/lib:/usr/lib"/>'
  fi

  # jciMMUI hosts libjciuiasystem.so (source fallback / Audio Off).
  if [ -f "${MOD_DIR}/libpatch-svcjcimmui.so" ]; then
    echo "--- patching jciMMUI (Audio Off fallback) ---"
    patch_service jciMMUI "${MOD_DIR}/libpatch-svcjcimmui.so"
  fi

  # --- Android Auto: install patched XML system attributes ---------------
  if includes_aa
  then
    for xml in aap_system_attributes.xml aap_system_attributes_UCP.xml
    do
      if [ -e "/etc/${xml}" ]
      then
        bak_orig "/etc/${xml}"
        cp "${MYDIR}/resources/${xml}" "/etc/${xml}"
        echo "Installed ${xml}"
      else
        echo "WARNING: /etc/${xml} absent, skipping"
      fi
    done
  fi

  # --- CarPlay: advertise nav support in the devmgr master template ------
  if includes_carplay
  then
    MASTER="/etc/devmgr_config_master.xml"
    if [ -f "$MASTER" ]
    then
      bak_orig "$MASTER"
      sed -i 's#<name>NaviSupported</name><value>FALSE</value>#<name>NaviSupported</name><value>TRUE</value>#' "$MASTER"
      echo "set NaviSupported=TRUE in ${MASTER}"
    else
      echo "WARNING: ${MASTER} absent, NaviSupported not set"
    fi
  fi

  sync
  echo "=== oem-aa-mod ${MODE_LABEL} install complete ==="

  killall -q jci-dialog
  /jci/tools/jci-dialog --info --title="oem-aa-mod - ${MODE_LABEL}" --text="${MODE_LABEL} installation complete!\nYou can remove the USB drive.\nRebooting in 5 seconds..." --no-cancel &

else
  # ============================================================
  # UNINSTALL
  # ============================================================
  exec > "${MYDIR}/logs/uninstall${LOG_SUFFIX}.log" 2>&1
  echo "=== oem-aa-mod ${MODE_LABEL} uninstall start ==="

  /jci/tools/jci-dialog --info --title="oem-aa-mod - ${MODE_LABEL}" --text="Uninstalling ${MODE_LABEL}...\nDo not remove USB drive." --no-cancel &

  # --- Restore sm configs (fall back to line-stripping) ------------------
  if [ "$MODE" = "both" ]
  then
    for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf
    do
      [ -f "$conf" ] || continue
      if ! restore_orig "$conf"
      then
        echo "  ${conf}.orig not found; stripping injected lines"
        unpatch_service jciAAPA    libpatch-blmjciaapa.so
        unpatch_service jcinavi    libpatch-svcjcinavi.so
        unpatch_service jciCARPLAY libpatch-blmjcicarplay.so
        unpatch_service jciMMUI    libpatch-svcjcimmui.so
        # the CarPlay LD_LIBRARY_PATH line has no .so token; strip it explicitly
        strip_carplay_ldpath "$conf"
        unpatch_ble_sm_file "$conf"
      fi
    done
  else
    # A feature-only uninstall must not restore the whole config because the
    # other feature may still be installed in the same file.
    if includes_aa
    then
      unpatch_service jciAAPA libpatch-blmjciaapa.so
      unpatch_service jcinavi libpatch-svcjcinavi.so
    fi
    if includes_carplay
    then
      unpatch_service jciCARPLAY libpatch-blmjcicarplay.so
      for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf
      do
        [ -f "$conf" ] || continue
        strip_carplay_ldpath "$conf"
        unpatch_ble_sm_file "$conf"
      done
    fi
    for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf
    do
      [ -f "$conf" ] || continue
      if includes_aa
      then
        sed -i '/name="jciAAPA"/ s/reset_board="no"/reset_board="yes"/' "$conf"
        sed -i '/name="jcinavi"/ s/reset_board="no"/reset_board="yes"/' "$conf"
      fi
      if includes_carplay
      then
        sed -i '/name="jciCARPLAY"/ s/reset_board="no"/reset_board="yes"/' "$conf"
      fi
    done
  fi

  # --- Restore Android Auto XML configs ----------------------------------
  if includes_aa
  then
    for xml in /etc/aap_system_attributes.xml /etc/aap_system_attributes_UCP.xml
    do
      restore_orig "$xml" || echo "  ${xml}.orig not found, skipping"
    done
  fi

  # --- Restore CarPlay devmgr master (or revert NaviSupported) -----------
  if includes_carplay
  then
    MASTER="/etc/devmgr_config_master.xml"
    if [ -f "$MASTER" ] && ! restore_orig "$MASTER"
    then
      sed -i 's#<name>NaviSupported</name><value>TRUE</value>#<name>NaviSupported</name><value>FALSE</value>#' "$MASTER"
      echo "  reverted NaviSupported=FALSE in ${MASTER}"
    fi
  fi

  # --- Remove installed libraries and config -----------------------------
  if includes_aa
  then
    for file in libpatch-blmjciaapa.so libpatch-svcjcinavi.so
    do
      rm -f "${MOD_DIR}/${file}" && echo "Removed ${file}"
    done
  fi
  if includes_carplay
  then
    for file in libpatch-blmjcicarplay.so libpatch-carplay.conf
    do
      rm -f "${MOD_DIR}/${file}" && echo "Removed ${file}"
    done
  fi

  # --- Remove the speed-limit UDP / serial / BLE daemons ----------------
  if includes_carplay
  then
    killall -q splim_udpd 2>/dev/null
    rm -f "${MOD_DIR}/splim_udpd" && echo "Removed splim_udpd"
    rm -f /data_persist/splim_udpd_start.sh && echo "Removed splim_udpd_start.sh"
    killall -q splim_seriald 2>/dev/null
    rm -f "${MOD_DIR}/splim_seriald" && echo "Removed splim_seriald"
    rm -f /data_persist/splim_seriald_start.sh && echo "Removed splim_seriald_start.sh"
    killall -q vmhud_bled 2>/dev/null || true
    rm -rf /data_persist/vmhud-ble && echo "Removed /data_persist/vmhud-ble"
    rm -f /jci/scripts/vmhud-ble-before-bds.sh /jci/scripts/vmhud-ble-start.sh && echo "Removed vmhud-ble boot scripts"
    rm -f /data_persist/splim_seriald.lock /data_persist/splim /data_persist/splim.tmp \
          /tmp/splim_seriald.lock /tmp/vmhud_bled.lock /tmp/splim /tmp/splim.tmp \
          /tmp/splim_over /tmp/splim_over.tmp \
          /tmp/vmnav /tmp/vmnav.tmp \
          /tmp/vmnextsplim /tmp/vmnextsplim.tmp \
          /tmp/vmhud_debug /tmp/vmhud_debug.tmp
  fi

  # Shared Audio Off fallback stays while any AA/CarPlay shim remains.
  aa_gone=0
  cp_gone=0
  [ ! -e "${MOD_DIR}/libpatch-blmjciaapa.so" ] &&
    [ ! -e "${MOD_DIR}/libpatch-svcjcinavi.so" ] && aa_gone=1
  [ ! -e "${MOD_DIR}/libpatch-blmjcicarplay.so" ] && cp_gone=1
  if [ "$aa_gone" -eq 1 ] && [ "$cp_gone" -eq 1 ]
  then
    unpatch_service jciMMUI libpatch-svcjcimmui.so
    for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf
    do
      [ -f "$conf" ] || continue
      sed -i '/name="jciMMUI"/ s/reset_board="no"/reset_board="yes"/' "$conf"
    done
    rm -f "${MOD_DIR}/libpatch-svcjcimmui.so" "${MOD_DIR}/libpatch.conf"
    echo "Removed libpatch-svcjcimmui.so and libpatch.conf"
  fi

  # Once the last feature is gone, restore the pristine service configs and
  # remove the shared backups left by feature-only uninstalls.
  if [ "$MODE" != "both" ] &&
     [ ! -e "${MOD_DIR}/libpatch-blmjciaapa.so" ] &&
     [ ! -e "${MOD_DIR}/libpatch-svcjcinavi.so" ] &&
     [ ! -e "${MOD_DIR}/libpatch-blmjcicarplay.so" ] &&
     [ ! -e "${MOD_DIR}/libpatch-svcjcimmui.so" ]
  then
    for conf in /jci/sm/sm.conf /jci/sm/sm_WCP.conf
    do
      [ -f "$conf" ] && restore_orig "$conf"
    done
  fi

  # Clean up any residual stage_wifi.sh edits
  if [ -f /jci/scripts/stage_wifi.sh.bak ]; then
    cp -a /jci/scripts/stage_wifi.sh.bak /jci/scripts/stage_wifi.sh && rm -f /jci/scripts/stage_wifi.sh.bak
  elif grep -q "sshd" /jci/scripts/stage_wifi.sh 2>/dev/null; then
    sed -i '/sshd/d' /jci/scripts/stage_wifi.sh 2>/dev/null
  fi

  rmdir "$MOD_DIR" 2>/dev/null && echo "Removed ${MOD_DIR} directory"

  sync
  echo "=== oem-aa-mod ${MODE_LABEL} uninstall complete ==="

  killall -q jci-dialog
  /jci/tools/jci-dialog --info --title="oem-aa-mod - ${MODE_LABEL}" --text="${MODE_LABEL} uninstall complete!\nYou can remove the USB drive.\nRebooting in 5 seconds..." --no-cancel &

fi

sleep 5
killall -q jci-dialog
reboot
exit 0
