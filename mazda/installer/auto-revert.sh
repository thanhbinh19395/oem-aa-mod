#!/bin/sh
# ============================================================================
#  auto-revert.sh - Non-interactive Emergency Rollback Script for Mazda CMU
#  Automatically restores stock system and removes all oem-aa-mod patches.
#  Runs with root privileges via CVE-2024-8359, dataRetrieval, or MP3-XSS.
# ============================================================================

hwclock --hctosys 2>/dev/null
echo 1 > "/sys/class/gpio/Watchdog Disable/value" 2>/dev/null
mount -o rw,remount / 2>/dev/null

MYDIR=$(dirname "$(readlink -f "$0" 2>/dev/null || echo "$0")")
mount -o rw,remount "${MYDIR}" 2>/dev/null

mkdir -p "${MYDIR}/logs"
exec > "${MYDIR}/logs/auto_revert.log" 2>&1

echo "=== oem-aa-mod Auto-Revert Emergency Recovery Start ==="
echo "Date: $(date 2>/dev/null || echo 'unknown')"

# Show non-blocking emergency notification on screen (if display service is running)
killall -q jci-dialog 2>/dev/null
/jci/tools/jci-dialog --info \
  --title="oem-aa-mod - Emergency Recovery" \
  --text="EMERGENCY RECOVERY IN PROGRESS...\nRestoring stock system to factory state.\nDo NOT remove USB drive!" \
  --no-cancel 2>/dev/null &

# ---------------------------------------------------------------------------
# Helper functions
# ---------------------------------------------------------------------------
restore_orig() {
  f="$1"
  if [ -e "${f}.orig" ]; then
    cp -a "${f}.orig" "$f"
    rm -f "${f}.orig"
    echo "  restored ${f} from .orig backup"
    return 0
  fi
  return 1
}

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

unoptimize_sm_conf() {
  conf="$1"
  [ -f "$conf" ] || return 0
  awk '
    BEGIN {
        split("jcitv jcidvd jciCD jciDAB jciSXMS jciXMMGR jcitraffic blm_ira_pandora irs_server blm_ira_stitcher irsstitcher_server blm_ira_aha offboard_service kapture jciITTS jciITT jciVUI jciVdtcon jciblmVdt jciDriverid jciIdm aap_service jciAAPA", all_svcs, " ")
        for (i in all_svcs) en[all_svcs[i]] = 1
        in_cmt = 0; owner = ""; seen_cd = 0; seen_sxms = 0
    }
    function spaces(n,   s) { s = ""; while (n-- > 0) s = s " "; return s }
    function mask(s,   out, p) {
        out = ""
        while (s != "") {
            if (in_cmt) {
                p = index(s, "-->")
                if (!p) { out = out spaces(length(s)); s = "" }
                else { out = out spaces(p + 2); s = substr(s, p + 3); in_cmt = 0 }
            } else {
                p = index(s, "<!--")
                if (!p) { out = out s; s = "" }
                else { out = out substr(s, 1, p - 1) spaces(4); s = substr(s, p + 4); in_cmt = 1 }
            }
        }
        return out
    }
    {
        line = $0; m = mask(line)
        if (match(m, /<service[ \t]+[^>]*>/)) {
            tag = substr(line, RSTART, RLENGTH)
            if (match(tag, /[ \t]name="[^"]*"/)) {
                name = substr(tag, RSTART + 7, RLENGTH - 8)
                if (substr(tag, length(tag) - 1, 1) != "/") {
                    owner = name
                    if (owner == "jciMMUI") seen_cd = 0
                    if (owner == "jciXMDATA" || owner == "jcixmad") seen_sxms = 0
                }
                if ((name in en) && match(line, /[ \t]autorun="no"/)) {
                    sub(/autorun="no"/, "autorun=\"yes\"", line)
                }
            }
        }
        if ((owner == "stage_wifi" || owner == "stage_vr" || owner == "stage_gap2") &&
            m ~ /<dependency[ \t]+type="service"[ \t]+value="stage_ir"[ \t]*\/>/) {
            sub(/value="stage_ir"/, "value=\"blm_ira_aha\"", line)
        }
        if (owner == "jciMMUI" && m ~ /<dependency[ \t]+type="service"[ \t]+value="jciCD"[ \t]*\/>/) {
            seen_cd = 1
        }
        if ((owner == "jciXMDATA" || owner == "jcixmad") && m ~ /<dependency[ \t]+type="service"[ \t]+value="jciSXMS"[ \t]*\/>/) {
            seen_sxms = 1
        }
        if (m ~ /<\/service[ \t]*>/) {
            if (owner == "jciMMUI" && !seen_cd) {
                print "            <dependency type=\"service\" value=\"jciCD\"/>"
            }
            if ((owner == "jciXMDATA" || owner == "jcixmad") && !seen_sxms) {
                print "\t\t\t<dependency type=\"service\" value=\"jciSXMS\"/>"
            }
            owner = ""
        }
        print line
    }
  ' "$conf" > /tmp/oaam.smunopt && safe_replace /tmp/oaam.smunopt "$conf" &&
    echo "  restored optimized CMU services in ${conf}"
  rm -f /tmp/oaam.smunopt
}

unpatch_conf() {
  conf="$1"
  [ -f "$conf" ] || return 0

  if restore_orig "$conf"; then
    echo "  restored ${conf} from pristine backup"
  else
    echo "  ${conf}.orig not found; stripping patch lines"
    for token in libpatch-blmjciaapa.so libpatch-svcjcinavi.so libpatch-blmjcicarplay.so libpatch-svcjcimmui.so; do
      if grep -q "$token" "$conf"; then
        grep -v "$token" "$conf" > /tmp/oaam.clean && safe_replace /tmp/oaam.clean "$conf"
        rm -f /tmp/oaam.clean
        echo "  removed ${token} lines from ${conf}"
      fi
    done
    strip_carplay_ldpath "$conf"
    if grep -q "vmhud_ble_" "$conf"; then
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
      ' "$conf" > /tmp/oaam.ble.clean && safe_replace /tmp/oaam.ble.clean "$conf"
      rm -f /tmp/oaam.ble.clean
      echo "  removed vmhud_ble_* entries from ${conf}"
    fi
    unoptimize_sm_conf "$conf"
  fi

  # Restore OEM watchdog reset behavior
  for svc in jciAAPA jcinavi jciCARPLAY jciMMUI; do
    sed -i "/name=\"${svc}\"/ s/reset_board=\"no\"/reset_board=\"yes\"/" "$conf" 2>/dev/null
  done
}

# ---------------------------------------------------------------------------
# 1. Restore Service Manager configs (/jci/sm/sm*.conf)
# ---------------------------------------------------------------------------
echo "--- Restoring Service Manager configs ---"
unpatch_conf /jci/sm/sm.conf
unpatch_conf /jci/sm/sm_WCP.conf

# ---------------------------------------------------------------------------
# 2. Restore Android Auto XML configs
# ---------------------------------------------------------------------------
echo "--- Restoring Android Auto XML configs ---"
for xml in /etc/aap_system_attributes.xml /etc/aap_system_attributes_UCP.xml; do
  restore_orig "$xml" || echo "  ${xml}.orig not found, skipping"
done

# ---------------------------------------------------------------------------
# 3. Restore CarPlay devmgr master config
# ---------------------------------------------------------------------------
echo "--- Restoring CarPlay devmgr master config ---"
MASTER="/etc/devmgr_config_master.xml"
if [ -f "$MASTER" ]; then
  if ! restore_orig "$MASTER"; then
    sed -i 's#<name>NaviSupported</name><value>TRUE</value>#<name>NaviSupported</name><value>FALSE</value>#' "$MASTER" 2>/dev/null
    echo "  reverted NaviSupported=FALSE in ${MASTER}"
  fi
fi

# ---------------------------------------------------------------------------
# 3b. Restore CMU boot Disclaimer timeout (/jci/gui/apps/system/js/systemApp.js)
# ---------------------------------------------------------------------------
echo "--- Restoring systemApp.js Disclaimer timeout ---"
SYSAPP="/jci/gui/apps/system/js/systemApp.js"
if [ -f "$SYSAPP" ]; then
  if ! restore_orig "$SYSAPP"; then
    if grep -q '/\* VMHUD_OSD_BEGIN \*/' "$SYSAPP" 2>/dev/null; then
      awk '
        { line = $0; sub(/\r$/, "", line) }
        line == "/* VMHUD_OSD_BEGIN */" { if (blk || ++seen > 1) bad = 1; blk = 1; next }
        line == "/* VMHUD_OSD_END */"   { if (!blk) bad = 1; blk = 0; next }
        !blk { print }
        END { if (bad || blk) exit 1 }
      ' "$SYSAPP" > /tmp/oaam.sysapp.clean &&
        safe_replace /tmp/oaam.sysapp.clean "$SYSAPP" &&
        echo "  stripped VMHUD_OSD block from ${SYSAPP}"
      rm -f /tmp/oaam.sysapp.clean
    fi
    if grep -q "this\._disclaimerTime\.remaining = 100;" "$SYSAPP" 2>/dev/null; then
      sed 's/this\._disclaimerTime\.remaining = 100;/this._disclaimerTime.remaining = 3500;/g' "$SYSAPP" > /tmp/oaam.sysapp
      if safe_replace /tmp/oaam.sysapp "$SYSAPP"; then
        echo "  reverted Disclaimer timeout to 3500ms in ${SYSAPP}"
      fi
      rm -f /tmp/oaam.sysapp
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 4. Clean up any residual stage_wifi.sh / SSH modifications
# ---------------------------------------------------------------------------
echo "--- Cleaning up network / SSH overrides ---"
if [ -f /jci/scripts/stage_wifi.sh.bak ]; then
  cp -a /jci/scripts/stage_wifi.sh.bak /jci/scripts/stage_wifi.sh && rm -f /jci/scripts/stage_wifi.sh.bak
  echo "  restored stage_wifi.sh from backup"
elif grep -q "sshd" /jci/scripts/stage_wifi.sh 2>/dev/null; then
  sed -i '/sshd/d' /jci/scripts/stage_wifi.sh 2>/dev/null
  echo "  removed sshd line from stage_wifi.sh"
fi

# ---------------------------------------------------------------------------
# 5. Stop running daemons and remove mod files
# ---------------------------------------------------------------------------
echo "--- Removing mod files and daemons ---"
killall -9 splim_seriald splim_udpd vmhud_bled 2>/dev/null
rm -rf /data_persist/oem-aa-mod /data_persist/vmhud-ble /data_persist/vmhud-osd
rm -f /jci/scripts/vmhud-ble-before-bds.sh /jci/scripts/vmhud-ble-start.sh
rm -f /data_persist/splim* /data_persist/splim_seriald_start.sh /data_persist/splim_udpd_start.sh
rm -f /tmp/hud-up-lock /tmp/vmhud_bled.lock /tmp/splim_seriald.lock /tmp/splim* /tmp/vmnav* /tmp/vmnextsplim* /tmp/vmhud_debug*

echo "=== Auto-Revert Complete: Stock system restored successfully ==="
sync
sleep 1
sync

# ---------------------------------------------------------------------------
# 6. Notify user and reboot
# ---------------------------------------------------------------------------
killall -q jci-dialog 2>/dev/null
/jci/tools/jci-dialog --info \
  --title="oem-aa-mod - Recovery Complete" \
  --text="AUTO-REVERT COMPLETE!\nStock system has been fully restored.\nYou can remove the USB drive.\nRebooting in 5 seconds..." \
  --no-cancel 2>/dev/null &

sleep 5
killall -q jci-dialog 2>/dev/null
echo "Rebooting system now..."
sync
reboot -f 2>/dev/null || reboot
