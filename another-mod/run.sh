#!/bin/sh
# Unified installer for the supplied Mazda Connect Gen 1 HUD package.
set -eu
PATH=/usr/sbin:/usr/bin:/sbin:/bin:/jci/bin
export PATH
package=$(CDPATH= cd -- "$(dirname "$0")" && pwd)
root=
persist=tmp/mnt/data_persist
action=menu
check=no
case "${1:-}" in
    '') ;;
    --install) action=install ;;
    --uninstall) action=uninstall ;;
    --check) action=install; check=yes ;;
    *) printf 'Usage: sh run.sh [--install|--uninstall|--check]\n' >&2; exit 2 ;;
esac

umask 077
log=
failure=
step=initialization
dialog_pid=
backup=
stage=
current=
bds_base=
work=
lock=$root/tmp/mazda-map-hud-install.lock
tracking=$persist/mazda-map-hud.active
lock_held=no
restore_root=no
watchdog="$root/sys/class/gpio/Watchdog Disable/value"
watchdog_restore=
complete=no

dismiss_dialog() {
    if [ -n "$dialog_pid" ]; then
        kill "$dialog_pid" 2>/dev/null || :
        dialog_pid=
    fi
}

notify() {
    [ -x "$root/jci/tools/jci-dialog" ] || return 0
    dismiss_dialog
    XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/tmp} "$root/jci/tools/jci-dialog" "$1" \
        --title='Mazda Map HUD' --text="$2" --no-cancel </dev/null >/dev/null 2>&1 &
    dialog_pid=$!
}

fail() {
    failure=$*
    printf 'ERROR: %s\n' "$failure" >&2
    exit 1
}

file_dest() {
    if [ "$1" = jci/bds/BdsConfiguration.xml ] && [ -n "$bds_base" ]; then
        printf '%s/BdsConfiguration.xml\n' "$bds_base"
    else
        printf '%s/%s\n' "$root" "$1"
    fi
}

pause_watchdog() {
    if [ ! -e "$watchdog" ]; then
        printf 'Watchdog Disable GPIO unavailable on this CMU.\n'
        return 0
    fi
    watchdog_before=$(cat "$watchdog") || fail 'Cannot read the CMU watchdog state.'
    case "$watchdog_before" in
        1) printf 'Watchdog already disabled. Keeping the original state.\n' ;;
        0)
            watchdog_restore=$watchdog_before
            printf '%s\n' 1 > "$watchdog" || fail 'Cannot disable the CMU watchdog.'
            [ "$(cat "$watchdog")" = 1 ] || fail 'CMU watchdog disable did not take effect.'
            printf 'Watchdog temporarily disabled.\n'
            ;;
        *) fail 'Unexpected CMU watchdog GPIO value.' ;;
    esac
}

restore_watchdog() {
    [ -n "$watchdog_restore" ] || return 0
    if printf '%s\n' "$watchdog_restore" > "$watchdog" &&
       [ "$(cat "$watchdog")" = "$watchdog_restore" ]; then
        watchdog_restore=
        printf 'Watchdog original state restored.\n'
        return 0
    fi
    printf 'ERROR: Could not restore the CMU watchdog state.\n' >&2
    return 1
}

cleanup() {
    result=$?
    trap - EXIT HUP INT TERM
    if [ "$complete" = no ] && [ -n "$backup" ]; then
        while IFS= read -r relative; do
            dest=$(file_dest "$relative")
            if [ -f "$backup/$relative" ]; then
                rollback=$(mktemp "${dest%/*}/.hud-rollback.XXXXXX") || rollback=
                if [ -z "$rollback" ] || ! cp -p "$backup/$relative" "$rollback" ||
                    ! mv -f "$rollback" "$dest"; then
                    [ -z "$rollback" ] || rm -f "$rollback" || :
                    printf 'Could not restore %s from %s\n' "$dest" "$backup" >&2
                fi
            else
                rm -f "$dest" || printf 'Could not undo %s\n' "$dest" >&2
            fi
        done < "$work/applied"
        sync || :
    fi
    [ -z "$stage" ] || rm -f "$stage" || :
    if [ -n "$bds_base" ] && ! umount "$bds_base"; then
        printf 'Could not release temporary BDS mount %s\n' "$bds_base" >&2
        work=
    fi
    if [ "$restore_root" = yes ]; then
        mount -o remount,ro / || printf 'Root remains read-write until reboot.\n' >&2
    fi
    if ! restore_watchdog; then
        result=1
        [ -n "$failure" ] || failure='Could not restore the CMU watchdog state.'
    fi
    [ "$lock_held" = no ] || rmdir "$lock" || :
    [ -z "$work" ] || rm -rf "$work"
    if [ "$result" -ne 0 ]; then
        [ -n "$failure" ] || failure="Failed during $step (exit $result)."
        printf 'ERROR: %s\n' "$failure" >&2
        if [ "$check" = no ]; then
            notify --error "$failure\\nLog: $log"
        fi
    fi
    if [ -n "$log" ]; then
        printf 'Result: %s, exit: %s\n' "$action" "$result"
        tail -n 25 "$log" >&3 || :
        printf 'Full log: %s\n' "$log" >&3
    fi
    exit "$result"
}
trap cleanup EXIT
trap 'failure="Interrupted during $step."; exit 1' HUP INT TERM

if [ "$check" = no ]; then
    exec 3>&1
    if mkdir -p "$package/logs" 2>/dev/null; then
        log=$(mktemp "$package/logs/mazda-map-hud.XXXXXX" 2>/dev/null) || log=
    fi
    if [ -z "$log" ] && [ -d "$root/$persist" ]; then
        log=$(mktemp "$root/$persist/mazda-map-hud-log.XXXXXX" 2>/dev/null) || log=
    fi
    [ -n "$log" ] || log=$(mktemp /tmp/mazda-map-hud-log.XXXXXX)
    printf 'Log: %s\n' "$log" >&3
    exec >> "$log" 2>&1
    printf 'Mazda Map HUD | %s | package=%s\n' "$(date)" "$package"
fi

if [ "$action" = menu ]; then
    [ -x "$root/jci/tools/jci-dialog" ] || fail 'Dialog unavailable. Use --install, --uninstall or --check via SSH.'
    step='action selection'
    choice=0
    XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/tmp} "$root/jci/tools/jci-dialog" --3-button-dialog \
        --title='Mazda Map HUD' --text='Install or restore the previous Mazda Map HUD configuration?' \
        --ok-label='Install' --cancel-label='Uninstall' --button3-label='Cancel' || choice=$?
    printf 'Dialog exit code: %s\n' "$choice"
    case "$choice" in
        0) action=install ;;
        1) action=uninstall ;;
        2) action=cancel; printf 'Cancelled.\n'; exit 0 ;;
        *) fail "Could not run the action dialog (exit $choice)." ;;
    esac
fi

step='CMU preflight'
printf 'Action: %s\n' "$action"
if [ "$check" = no ]; then
    case "$action" in
        install) notify --info 'Installing Android Auto HUD, CarPlay HUD and VietMap BLE.\nDo not remove the USB drive.' ;;
        uninstall) notify --info 'Restoring the previous Mazda Map HUD configuration.\nDo not remove the USB drive.' ;;
    esac
fi
[ "$check" = yes ] || [ "$(id -u)" = 0 ] || fail 'Run as root on the CMU.'
[ -d "$root/$persist" ] && [ -d "$root/data_persist" ] &&
    [ "$(readlink -f "$root/$persist")" = "$(readlink -f "$root/data_persist")" ] ||
    fail 'The CMU data_persist mount is unavailable or the two aliases differ.'
work=$(mktemp -d /tmp/mazda-map-hud-install.XXXXXX)
: > "$work/plan"
: > "$work/applied"
regular() {
    [ -f "$1" ] && [ ! -L "$1" ]
}

plan() {
    [ "$2" = remove ] || regular "$2" || fail "Missing regular file $2"
    plan_dest=$(file_dest "$3")
    [ ! -L "$plan_dest" ] && { [ ! -e "$plan_dest" ] || [ -f "$plan_dest" ]; } ||
        fail "Unexpected destination /$3"
    if [ "$1" = remove ]; then
        [ -e "$plan_dest" ] || return 0
    elif [ "$1" != restore ] && cmp -s "$2" "$plan_dest"; then
        if [ "$1" = preserve ] ||
            [ "$(stat -c %a "$plan_dest" 2>/dev/null || :)" = "${1#0}" ]; then
            return 0
        fi
    fi
    printf '%s\t%s\t%s\n' "$1" "$2" "$3" >> "$work/plan"
}

patch_sm() {
    awk '
    function error_at(pos, reason, prefix, line) {
        prefix = substr(doc, 1, pos - 1)
        line = gsub(/\n/, "\n", prefix) + 1
        printf "%s:%d: %s\n", FILENAME, line, reason > "/dev/stderr"
        exit 1
    }
    function blank(s) {
        gsub(/[^[:space:]]/, " ", s)
        return s
    }
    function without_comments(s, at, out) {
        out = ""
        while (length(s)) {
            if (comment) {
                at = index(s, "-->")
                if (!at) return out blank(s)
                out = out blank(substr(s, 1, at + 2))
                s = substr(s, at + 3)
                comment = 0
            } else {
                at = index(s, "<!--")
                if (!at) return out s
                out = out substr(s, 1, at - 1)
                s = substr(s, at)
                comment = 1
            }
        }
        return out
    }
    function tag_end(s, begin, i, c, quote) {
        for (i = begin; i <= length(s); ++i) {
            c = substr(s, i, 1)
            if (quote != "") {
                if (c == quote) quote = ""
            } else if (c == "\"" || c == q) {
                quote = c
            } else if (c == ">") {
                return i
            }
        }
        return 0
    }
    function attr(s, key, fragment, quote) {
        attr_found = 0
        if (!match(s, "[[:space:]]" key "[[:space:]]*=[[:space:]]*"))
            return ""
        fragment = substr(s, RSTART + RLENGTH)
        quote = substr(fragment, 1, 1)
        if (quote != "\"" && quote != q) return ""
        attr_end = index(substr(fragment, 2), quote)
        if (!attr_end) return ""
        attr_found = 1
        return substr(fragment, 2, attr_end - 1)
    }
    function owned_lib(token, base, managed) {
        base = token
        sub(/^.*\//, "", base)
        sub(/\.[0-9]+(\.[0-9]+)*$/, "", base)
        sub(/-(debug|release)\.so$/, ".so", base)
        for (managed in lib) {
            if (base == lib[managed]) return base
        }
        return ""
    }
    function canonical(name, dir) {
        dir = name == "jciCARPLAY" ? "cp-hud-mod" : "oem-aa-mod"
        return "/data_persist/" dir "/" lib[name]
    }
    function add_env(token) {
        if (token == "" || (token in seen)) return
        seen[token] = 1
        if (merged == "") merged = token
        else merged = merged " " token
    }
    function standalone(s, first, last, line, after, look) {
        line = first
        while (line > 1 && substr(s, line - 1, 1) != "\n") --line
        after = index(substr(s, last + 1), "\n")
        if (!after) return 0
        look = substr(s, line, first - line)
        if (look !~ /^[ \t\r]*$/) return 0
        look = substr(s, last + 1, after - 1)
        if (look !~ /^[ \t\r]*$/) return 0
        remove_first = line
        remove_last = last + after
        return 1
    }
    function with_children(body, children, pos, lead) {
        match(body, /[ \t]*$/)
        pos = RSTART
        lead = substr(body, 1, pos - 1)
        if (lead !~ /\n$/) lead = lead "\n"
        return lead children substr(body, pos)
    }
    function patch_body(raw, code, name, base, cursor, pos, at, finish, tag, env, is_owned, n, i, value, own, token, out, more, libpath) {
        for (token in seen) delete seen[token]
        merged = ""
        cursor = pos = 1
        while (match(substr(code, pos), /<(environ_var|dependency)[[:space:]\/ >]/)) {
            at = pos + RSTART - 1
            finish = tag_end(code, at)
            if (!finish) error_at(base + at - 1, "unfinished element in " name)
            tag = substr(code, at, finish - at + 1)
            pos = finish + 1
            is_owned = 0
            if (name == "bds" && tag ~ /^<dependency[[:space:]]/) {
                is_owned = (attr(tag, "value") == before)
            } else if (name != "bds" && tag ~ /^<environ_var[[:space:]]/) {
                env = attr(tag, "env_name")
                if (!attr_found) error_at(base + at - 1, "missing env_name in " name)
                if (env == "LD_LIBRARY_PATH") libpath = 1
                if (env == "LD_PRELOAD") {
                    value = attr(tag, "env_value")
                    if (!attr_found)
                        error_at(base + at - 1, "cannot read LD_PRELOAD in " name)
                    if (tag !~ /\/[[:space:]]*>$/) {
                        if (!match(substr(code, finish + 1), /^[[:space:]]*<\/environ_var[[:space:]]*>/))
                            error_at(base + at - 1, "LD_PRELOAD element has no closing tag in " name)
                        finish += RLENGTH
                        pos = finish + 1
                    }
                    n = split(value, values, /[[:space:]:]+/)
                    for (i = 1; i <= n; ++i) {
                        own = owned_lib(values[i])
                        if (own == "") add_env(values[i])
                        else if (own == lib[name]) add_env(canonical(name))
                    }
                    is_owned = 1
                }
            }
            if (!is_owned) continue
            if (standalone(raw, at, finish) && remove_first >= cursor) {
                at = remove_first
                finish = remove_last
            }
            out = out substr(raw, cursor, at - cursor)
            cursor = finish + 1
        }
        out = out substr(raw, cursor)
        if (name == "bds") {
            more = "            <dependency type=\"service\" value=\"" before "\"/>\n"
        } else {
            add_env(canonical(name))
            if (merged ~ /"/) error_at(base, "unsupported quote inside LD_PRELOAD in " name)
            if (name == "jciCARPLAY" && !libpath)
                more = "            <environ_var env_name=\"LD_LIBRARY_PATH\" env_value=\"/jci/lib:/usr/lib\"/>\n"
            more = more "            <environ_var env_name=\"LD_PRELOAD\" env_value=\"" merged "\"/>\n"
        }
        return with_children(out, more)
    }
    BEGIN {
        q = sprintf("%c", 39)
        lib["jciAAPA"] = "libpatch-blmjciaapa.so"
        lib["aap_service"] = "libpatch-aap_service.so"
        lib["jcinavi"] = "libpatch-svcjcinavi.so"
        lib["jciCARPLAY"] = "libpatch-blmjcicarplay.so"
        before = "vietmap_ble_before_bds"
        receiver = "vietmap_ble_receiver"
        pre = "        <service type=\"process\" name=\"" before "\" path=\"/jci/scripts/vietmap-ble-before-bds.sh\" autorun=\"yes\" user_account=\"root\" reset_board=\"no\" retry_count=\"0\" args=\"\" ready_flag=\"/tmp/vietmap_ble_before_bds.ready\" exit_allowed=\"yes\" started_after_exit_allowed=\"yes\">\n            <dependency type=\"service\" value=\"stage_3\"/>\n        </service>\n"
        post = "        <service type=\"process\" name=\"" receiver "\" path=\"/jci/scripts/vietmap-ble-start.sh\" autorun=\"yes\" user_account=\"root\" reset_board=\"no\" retry_count=\"0\" args=\"\" exit_allowed=\"yes\">\n            <dependency type=\"service\" value=\"bds\"/>\n        </service>\n"
    }
    {
        doc = doc $0 "\n"
        code = code without_comments($0) "\n"
    }
    END {
        if (comment) error_at(length(doc), "unfinished XML comment")
        cursor = pos = 1
        while (match(substr(code, pos), /<service[[:space:]>]/)) {
            at = pos + RSTART - 1
            last = tag_end(code, at)
            if (!last) error_at(at, "unfinished service declaration")
            tag = substr(code, at, last - at + 1)
            name = attr(tag, "name")
            if (!attr_found || name == "") error_at(at, "service declaration has no name")
            counts[name]++
            managed = (name == "bds" || (name in lib))
            erase = (name == before || name == receiver)
            start = last + 1
            if (tag ~ /\/[[:space:]]*>$/) {
                if (managed) error_at(at, "self-closing declaration for " name)
                close_first = close_last = last
            } else {
                if (!match(substr(code, start), /<\/service[[:space:]]*>/))
                    error_at(at, "missing closing service tag for " name)
                close_first = start + RSTART - 1
                close_last = close_first + RLENGTH - 1
            }
            if (erase) {
                first = at
                finish = close_last
                if (standalone(doc, at, close_last) && remove_first >= cursor) {
                    first = remove_first
                    finish = remove_last
                }
                result = result substr(doc, cursor, first - cursor)
                cursor = finish + 1
            } else if (managed) {
                replacement = substr(doc, at, last - at + 1) \
                    patch_body(substr(doc, start, close_first - start),
                               substr(code, start, close_first - start), name, start) \
                    substr(doc, close_first, close_last - close_first + 1)
                if (name == "bds") {
                    if (standalone(doc, at, close_last) && remove_first >= cursor) {
                        replacement = pre substr(doc, remove_first, at - remove_first) replacement \
                            substr(doc, close_last + 1, remove_last - close_last) post
                        at = remove_first
                        close_last = remove_last
                    } else {
                        replacement = "\n" pre replacement "\n" post
                    }
                }
                result = result substr(doc, cursor, at - cursor) replacement
                cursor = close_last + 1
            }
            pos = close_last + 1
        }
        if (counts["bds"] != 1) error_at(1, "expected one bds service, found " counts["bds"] + 0)
        if (counts["stage_3"] != 1) error_at(1, "expected one stage_3 service, found " counts["stage_3"] + 0)
        for (name in lib) {
            if (counts[name] != 1) error_at(1, "expected one " name " service, found " counts[name] + 0)
        }
        printf "%s%s", result, substr(doc, cursor)
    }' "$1"
}

patch_aap() {
    awk -v internal="$2" '
    { xml = xml $0 "\n" }
    END {
        pat = "<navigation>[[:space:]]*<subscribe>[[:space:]]*(TRUE|FALSE)[[:space:]]*</subscribe>([[:space:]]*<cluster_type>[[:space:]]*[^<]*</cluster_type>)?[[:space:]]*</navigation>"
        if (!match(xml, pat)) exit 1
        first = RSTART
        tail = substr(xml, RSTART + RLENGTH)
        if (tail ~ /<navigation>/ || substr(xml, 1, first - 1) ~ /<navigation>/) exit 1
        xml = substr(xml, 1, first - 1) "<navigation>\n                <subscribe>TRUE</subscribe>\n                <cluster_type>ENUM</cluster_type>\n            </navigation>" tail
        if (xml !~ /<touch_screen>/) {
            if (sub(/<input_devices>/, "<input_devices>\n            <touch_screen>\n                <use_internally>" internal "</use_internally>\n                <path>/dev/input/filtered-touchscreen0</path>\n                <type>AAP_TOUCH_SCREEN_TYPE_CAPACITIVE</type>\n                <as_secondary_input>false</as_secondary_input>\n            </touch_screen>", xml) != 1)
                exit 1
        }
        printf "%s", xml
    }' "$1"
}

history_dir() {
    case "$1" in
        mazda-map-hud-backup.??????) ;;
        *) fail 'Invalid installer backup name.' ;;
    esac
    case "$1" in *[!A-Za-z0-9.-]*) fail 'Invalid installer backup name.' ;; esac
    history=$root/$persist/$1
    [ -d "$history" ] && [ ! -L "$history" ] &&
        regular "$history/changes" && regular "$history/previous" ||
        fail "Installer backup is missing or incomplete: $history"
    printf '%s\n' "$history"
}

known_target() {
    case "$1" in
        "$persist"/oem-aa-mod/libpatch.conf|"$persist"/oem-aa-mod/libpatch-blmjciaapa.so|\
        "$persist"/oem-aa-mod/libpatch-aap_service.so|"$persist"/oem-aa-mod/libpatch-svcjcinavi.so|\
        "$persist"/cp-hud-mod/libpatch-blmjcicarplay.so|\
        "$persist"/vietmap-ble-radio/tpmsbt|"$persist"/vietmap-ble-radio/vietmap-h50|\
        "$persist"/vietmap-ble-radio/H50WireParameters.bin|"$persist"/vietmap-ble-radio/early.sh|\
        "$persist"/vietmap-ble-radio/enable-auto|"$persist"/dev/bin/90-vietmap-ble.autorun|\
        jci/scripts/vietmap-ble-before-bds.sh|jci/scripts/vietmap-ble-start.sh|jci/scripts/stage_3.sh|\
        jci/bds/BdsConfiguration.xml|jci/sm/sm.conf|jci/sm/sm_WCP.conf|\
        etc/aap_system_attributes.xml|etc/aap_system_attributes_UCP.xml|etc/devmgr_config_master.xml) return 0 ;;
        *) return 1 ;;
    esac
}

current_fingerprint() {
    if regular "$1"; then
        cksum < "$1" | awk '{ print $1 " " $2 }'
    elif [ ! -e "$1" ] && [ ! -L "$1" ]; then
        printf 'missing\n'
    else
        return 1
    fi
}

plan_uninstall() {
    step='reading the install history'
    [ -n "$current" ] || {
        printf 'No installation recorded by this installer.\n'
        notify --info 'No installation recorded by this installer.'
        return 0
    }
    : > "$work/visited"
    : > "$work/verified"
    : > "$work/restore"
    entry=$current
    while [ -n "$entry" ]; do
        if grep -Fxq "$entry" "$work/visited"; then
            fail 'The install history contains a loop.'
        fi
        printf '%s\n' "$entry" >> "$work/visited"
        folder=$(history_dir "$entry") || fail "Cannot read install history for $entry."
        while IFS='|' read -r relative expected; do
            known_target "$relative" && [ -n "$expected" ] ||
                fail "Invalid file in install history: $relative"
            if [ "$relative" = jci/bds/BdsConfiguration.xml ] &&
               [ -z "$bds_base" ] &&
               awk '$2 == "/jci/bds" || $2 == "/jci/bds/BdsConfiguration.xml" { hit=1 } END {exit !hit}' "$root/proc/mounts"; then
                [ -f "$root/tmp/vietmap-ble-radio/waa-coexist.ready" ] &&
                    cmp -s "$root/jci/bds/BdsConfiguration.xml" "$root/tmp/vietmap-ble-radio/BdsConfiguration.xml" ||
                    fail 'BDS configuration is mounted by another setup.'
                mkdir "$work/bds-base"
                mount --bind "$root/jci/bds" "$work/bds-base" ||
                    fail 'Cannot access the underlying BDS file.'
                bds_base=$work/bds-base
            fi
            if ! grep -Fxq "$relative" "$work/verified"; then
                dest=$(file_dest "$relative")
                [ "$(current_fingerprint "$dest")" = "$expected" ] ||
                    fail "File changed after installation: /$relative. Uninstall stopped."
                printf '%s\n' "$relative" >> "$work/verified"
            fi
            if regular "$folder/$relative"; then
                printf 'restore|%s|%s\n' "$folder/$relative" "$relative" >> "$work/restore"
            elif [ ! -e "$folder/$relative" ] && [ ! -L "$folder/$relative" ]; then
                printf 'remove|remove|%s\n' "$relative" >> "$work/restore"
            else
                fail "Invalid backup file: $folder/$relative"
            fi
        done < "$folder/changes"
        entry=$(cat "$folder/previous")
    done
    # Traversal visits the oldest backup last for any file changed more than once.
    awk -F '|' '{ last[$3]=NR; line[NR]=$0; key[NR]=$3 }
        END { for (i=1; i<=NR; i++) if (last[key[i]]==i) print line[i] }' \
        "$work/restore" > "$work/restore-final"
    while IFS='|' read -r mode payload relative; do
        plan "$mode" "$payload" "$relative"
    done < "$work/restore-final"
}

if [ "$check" = no ]; then
    mkdir "$lock" 2>/dev/null || fail 'Another Mazda Map HUD installation is running.'
    lock_held=yes
fi
if [ -e "$root/$tracking" ] || [ -L "$root/$tracking" ]; then
    regular "$root/$tracking" || fail 'Invalid active install record.'
    current=$(cat "$root/$tracking")
    [ -n "$current" ] || fail 'Empty active install record.'
    history_dir "$current" >/dev/null || fail 'Cannot read the active install record.'
fi

if [ "$action" = uninstall ]; then
    plan_uninstall
    [ -n "$current" ] || exit 0
else
step='checking Android Auto and BLE payloads'
conf=$package/oem-aa-mod/libpatch.conf
regular "$conf" || fail 'Missing packaged oem-aa-mod/libpatch.conf.'
awk '
    { sub(/#.*/, "") }
    /^[[:space:]]*use_protocol_v1_6[[:space:]]*=/ {
        count++
        sub(/^[^=]*=[[:space:]]*/, "")
        sub(/[[:space:]]*$/, "")
        if (tolower($0) == "true") enabled++
    }
    END {exit !(count == 1 && enabled == 1)}
' "$conf" || fail 'The packaged libpatch.conf must set use_protocol_v1_6 = true once.'
[ -f "$package/vietmap-ble-radio/H50WireParameters.bin" ] &&
    [ "$(wc -c < "$package/vietmap-ble-radio/H50WireParameters.bin" | awk '{print $1}')" = 32 ] ||
    fail 'H50WireParameters.bin must be exactly 32 bytes.'
[ -d "$root/jci/scripts" ] && regular "$root/jci/scripts/stage_3.sh" ||
    fail 'Missing the expected CMU startup scripts.'
regular "$root/jci/sm/sm.conf" || fail 'Missing /jci/sm/sm.conf.'
regular "$root/etc/devmgr_config_master.xml" || fail 'Missing /etc/devmgr_config_master.xml.'

# The BLE mux starts before BDS and configures its PTY through a RAM bind mount.
cat > "$work/vietmap-ble-before-bds.sh" <<'BOOT'
#!/bin/sh
trap ': >/tmp/vietmap_ble_before_bds.ready' EXIT
if [ -f /data_persist/vietmap-ble-radio/enable-auto ]; then
    sh /data_persist/vietmap-ble-radio/early.sh
fi
BOOT
cat > "$work/vietmap-ble-start.sh" <<'START'
#!/bin/sh
# Run under the Service Manager after the BDS ready dependency.
base=/data_persist/vietmap-ble-radio
state=/tmp/vietmap-ble-radio
[ -f "$base/enable-auto" ] && [ -f "$state/waa-coexist.ready" ] || exit 0
PATH=/usr/sbin:/usr/bin:/sbin:/bin:/jci/bin
export PATH

mkdir "$state/lock" 2>/dev/null || exit 0
trap 'rmdir "$state/lock"' EXIT
child=
trap 'if [ -n "$child" ]; then kill -TERM "$child" 2>/dev/null; wait "$child"; fi; exit 0' HUP INT TERM
while [ -f "$base/enable-auto" ]; do
    mux_pid=$(cat "$state/mux.pid" 2>/dev/null) || exit 1
    mux_exe=$(readlink "/proc/$mux_pid/exe" 2>/dev/null) || exit 1
    case "$mux_exe" in
        /data_persist/vietmap-ble-radio/tpmsbt|/tmp/mnt/data_persist/vietmap-ble-radio/tpmsbt|/mnt/data_persist/vietmap-ble-radio/tpmsbt) ;;
        *) exit 1 ;;
    esac
    if [ -c "$state/ttyLE" ] &&
       grep -q '"bds_ready":1' "$state/shim.json" 2>/dev/null &&
       grep -q '"le_ready":1' "$state/shim.json" 2>/dev/null; then
        # Rotate on retries, but keep the last failed session available.
        if [ -f /tmp/vietmap-h50-cmu.log ]; then
            mv -f /tmp/vietmap-h50-cmu.log /tmp/vietmap-h50-cmu.prev.log
        fi
        "$base/vietmap-h50" "$base/H50WireParameters.bin" </dev/null >/tmp/vietmap-h50-cmu.log 2>&1 &
        child=$!
        wait "$child"
        child=
        sleep 5
    else
        sleep 1
    fi
done
START

step="checking the CMU startup scripts"
stage3=$root/jci/scripts/stage_3.sh
awk '
    /^[[:space:]]*#/ {print; next}
    /^[[:space:]]*(sh|\/bin\/sh)[[:space:]]+\/(tmp\/mnt\/|mnt\/)?data_persist\/vietmap-ble-radio\/early[.]sh[[:space:]]*(&[[:space:]]*)?$/ {next}
    /\/data_persist\/vietmap-ble-radio\/early[.]sh/ {unsupported = 1}
    {print}
    END {if (unsupported) exit 1}
' "$stage3" > "$work/stage_3.sh" ||
    fail 'An unfamiliar legacy VietMap launcher exists in stage_3.sh.'
sh -n "$work/stage_3.sh" || fail 'The updated stage_3.sh has invalid shell syntax.'
sh -n "$package/vietmap-ble-radio/early.sh" || fail 'Invalid packaged BLE boot script.'

# If this installer is upgrading a running RAM mux, leave its bind mount alone.
# On an old manual setup, migrate only the known VietMap ttyBDS paths.
step="checking the BDS UART configuration"
bds=$root/jci/bds/BdsConfiguration.xml
regular "$bds" || fail 'Missing /jci/bds/BdsConfiguration.xml.'
if awk '$2 == "/jci/bds" || $2 == "/jci/bds/BdsConfiguration.xml" { hit=1 } END {exit !hit}' "$root/proc/mounts"; then
    [ -f "$root/tmp/vietmap-ble-radio/waa-coexist.ready" ] &&
        cmp -s "$bds" "$root/tmp/vietmap-ble-radio/BdsConfiguration.xml" ||
        fail 'BDS configuration is mounted by another setup.'
else
    sed 's@serPort="/tmp/vietmap-ble-radio/ttyBDS"@serPort="/dev/ttymxc3"@g
         s@phyport="/tmp/vietmap-ble-radio/ttyBDS"@phyport="/dev/ttymxc3"@g' \
        "$bds" > "$work/BdsConfiguration.xml"
    grep -Eq '<transport[[:space:]].*transportType="UART".*initialBaudRate="115200"' "$work/BdsConfiguration.xml" &&
        grep -Fq 'serPort="/dev/ttymxc3"' "$work/BdsConfiguration.xml" &&
        grep -Fq 'phyport="/dev/ttymxc3"' "$work/BdsConfiguration.xml" ||
        fail 'The BLE mux requires a supported BDS UART configuration.'
    plan preserve "$work/BdsConfiguration.xml" jci/bds/BdsConfiguration.xml
fi

legacy=$root/$persist/dev/bin/90-vietmap-ble.autorun
if [ -e "$legacy" ]; then
    regular "$legacy" && grep -Eq '(^|[[:space:]])/data_persist/vietmap-ble-radio/early[.]sh([[:space:]]|$)' "$legacy" ||
        fail 'An unfamiliar 90-vietmap-ble.autorun exists.'
    plan remove remove "$persist/dev/bin/90-vietmap-ble.autorun"
fi

plan 0644 "$conf" "$persist/oem-aa-mod/libpatch.conf"
for lib in libpatch-blmjciaapa.so libpatch-aap_service.so libpatch-svcjcinavi.so; do
    [ -s "$package/oem-aa-mod/$lib" ] || fail "Missing payload $lib."
    plan 0644 "$package/oem-aa-mod/$lib" "$persist/oem-aa-mod/$lib"
done
[ -s "$package/cp-hud-mod/libpatch-blmjcicarplay.so" ] || fail 'Missing CarPlay HUD library.'
plan 0644 "$package/cp-hud-mod/libpatch-blmjcicarplay.so" "$persist/cp-hud-mod/libpatch-blmjcicarplay.so"
for exe in tpmsbt vietmap-h50; do
    [ -s "$package/vietmap-ble-radio/$exe" ] || fail "Missing payload $exe."
    plan 0755 "$package/vietmap-ble-radio/$exe" "$persist/vietmap-ble-radio/$exe"
done
plan 0600 "$package/vietmap-ble-radio/H50WireParameters.bin" "$persist/vietmap-ble-radio/H50WireParameters.bin"
plan 0644 "$package/vietmap-ble-radio/early.sh" "$persist/vietmap-ble-radio/early.sh"
plan 0755 "$work/vietmap-ble-before-bds.sh" jci/scripts/vietmap-ble-before-bds.sh
plan 0755 "$work/vietmap-ble-start.sh" jci/scripts/vietmap-ble-start.sh
plan preserve "$work/stage_3.sh" jci/scripts/stage_3.sh

# Preserve the target unit's other settings, especially AA certificates and video.
for name in aap_system_attributes.xml aap_system_attributes_UCP.xml; do
    xml=$root/etc/$name
    if [ "$name" = aap_system_attributes_UCP.xml ] && [ ! -e "$xml" ] && [ ! -L "$xml" ]; then
        continue
    fi
    regular "$xml" || fail "Missing regular file /etc/$name."
    internal=true
    [ "$name" != aap_system_attributes_UCP.xml ] || internal=false
    step="preparing /etc/$name"
    patch_aap "$xml" "$internal" > "$work/$name" ||
        fail "Cannot update navigation capability in /etc/$name."
    plan preserve "$work/$name" "etc/$name"
done
awk '
    { xml = xml $0 "\n" }
    END {
        navi = "<name>[[:space:]]*NaviSupported[[:space:]]*</name>[[:space:]]*<value>[[:space:]]*(TRUE|FALSE)[[:space:]]*</value>"
        id = "<name>[[:space:]]*NaviCompId[[:space:]]*</name>[[:space:]]*<value>[[:space:]]*(0[xX]5555|21845)[[:space:]]*</value>"
        if (gsub(navi, "<name>NaviSupported</name><value>TRUE</value>", xml) != 1 ||
            gsub(id, "<name>NaviCompId</name><value>21845</value>", xml) != 1) exit 1
        printf "%s", xml
    }
' "$root/etc/devmgr_config_master.xml" > "$work/devmgr_config_master.xml" ||
    fail 'The CarPlay NaviSupported or NaviCompId setting is missing or unexpected.'
plan preserve "$work/devmgr_config_master.xml" etc/devmgr_config_master.xml
for name in sm.conf sm_WCP.conf; do
    cfg=$root/jci/sm/$name
    if [ "$name" = sm_WCP.conf ] && [ ! -e "$cfg" ] && [ ! -L "$cfg" ]; then
        continue
    fi
    regular "$cfg" || fail "Unexpected /jci/sm/$name."
    step="preparing /jci/sm/$name"
    if ! patch_sm "$cfg" > "$work/$name" 2>"$work/sm-error"; then
        cat "$work/sm-error" >&2
        detail=$(tail -n 1 "$work/sm-error")
        case "$detail" in
            /jci/sm/*) fail "${detail#/jci/sm/}" ;;
            *) fail "Unable to merge $name. See the detailed log." ;;
        esac
    fi
    plan preserve "$work/$name" "jci/sm/$name"
done
plan 0644 "$package/vietmap-ble-radio/enable-auto" "$persist/vietmap-ble-radio/enable-auto"
fi

if [ ! -s "$work/plan" ] && [ "$action" = install ]; then
    printf 'oem-aa-mod, cp-hud-mod and vietmap-ble-radio are already up to date.\n'
    if [ "$check" = no ]; then notify --info 'Mazda Map HUD is already up to date.'; fi
    exit 0
fi
if [ "$check" = yes ]; then
    awk -F '\t' '{printf "%s /%s\n", ($1 == "remove" ? "Disable legacy file" : "Install or update"), $3}' "$work/plan"
    printf 'Preflight OK. CMU files were not changed.\n'
    exit 0
fi

step='temporarily disabling the CMU watchdog'
pause_watchdog
step='remounting the CMU system partition'
printf 'Preparing the system partition for writing.\n'
root_options=$(awk '$2 == "/" { options = $4 } END { print options }' "$root/proc/mounts")
case ",$root_options," in
    *,ro,*) mount -o remount,rw / || fail 'Unable to remount root read-write.'; restore_root=yes ;;
    *,rw,*) ;;
    *) fail 'Cannot determine the root mount options.' ;;
esac

step='creating the installer backup'
backup=$(mktemp -d "$root/$persist/mazda-map-hud-backup.XXXXXX")
printf 'Backup: %s\n' "$backup"
printf '%s\n' "$current" > "$backup/previous"
: > "$backup/changes"
if [ -n "$current" ]; then
    mkdir -p "$backup/$persist"
    cp -p "$root/$tracking" "$backup/$tracking"
fi
tab=$(printf '\t')
while IFS="$tab" read -r mode payload relative; do
    step="backing up /$relative"
    dest=$(file_dest "$relative")
    if [ -f "$dest" ]; then
        mkdir -p "$backup/${relative%/*}"
        cp -p "$dest" "$backup/$relative"
    fi
done < "$work/plan"

while IFS="$tab" read -r mode payload relative; do
    step="updating /$relative"
    dest=$(file_dest "$relative")
    if [ "$mode" = remove ]; then
        printf '%s\n' "$relative" >> "$work/applied"
        rm -f "$dest"
        printf 'Removed /%s\n' "$relative"
    else
        mkdir -p "${dest%/*}"
        stage=$(mktemp "${dest%/*}/.mazda-map-hud.XXXXXX")
        case "$mode" in
            restore) cp -p "$payload" "$stage" ;;
            preserve) cp -p "$dest" "$stage"; cat "$payload" > "$stage" ;;
            *) cp "$payload" "$stage"; chmod "$mode" "$stage" ;;
        esac
        printf '%s\n' "$relative" >> "$work/applied"
        mv -f "$stage" "$dest"
        stage=
        printf 'Updated /%s\n' "$relative"
    fi
    fingerprint=$(current_fingerprint "$dest")
    [ -n "$fingerprint" ] || fail "Cannot verify /$relative."
    printf '%s|%s\n' "$relative" "$fingerprint" >> "$backup/changes"
done < "$work/plan"

step='saving the installation record'
printf '%s\n' "$tracking" >> "$work/applied"
if [ "$action" = install ]; then
    stage=$(mktemp "$root/$persist/.mazda-map-hud-active.XXXXXX")
    printf '%s\n' "${backup##*/}" > "$stage"
    mv -f "$stage" "$root/$tracking"
    stage=
else
    rm -f "$root/$tracking"
fi
sync
complete=yes

if [ -n "$bds_base" ] && umount "$bds_base"; then bds_base=; fi
if [ "$restore_root" = yes ]; then
    mount -o remount,ro / && restore_root=no ||
        printf 'Root remains read-write until reboot.\n' >&2
fi
if [ "$action" = install ]; then summary='Installed all three components.'
else summary='Restored the pre-install configuration.'; fi
notify --info "$summary Rebooting in 5 seconds."
printf '%s Rebooting in 5 seconds.\n' "$summary"
sleep 5
dismiss_dialog
step='restoring the CMU watchdog'
restore_watchdog || fail "$summary Could not restore the CMU watchdog state."
step='rebooting the CMU'
reboot || fail "$summary Reboot the CMU manually."
