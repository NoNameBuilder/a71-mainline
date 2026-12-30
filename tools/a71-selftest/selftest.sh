#!/bin/sh
# Samsung Galaxy A71 (SM-A715F) mainline hardware self-test.
#
# Sourced by the selftest init when SELFTEST_SOURCED=1; also installed as
# /bin/selftest so it can be re-run from the USB ACM shell.

SELFTEST_PASS=0
SELFTEST_FAIL=0
SELFTEST_WARN=0
SELFTEST_LOG=/tmp/a71-selftest.log

FW_TARGET=/lib/firmware/qcom/sm7150/samsung/a71
FW_SOURCES=""
FW_MOUNTS=""
ROOT_MOUNTED=0
ROOT_DEV=""
FW_MISSING=""

log_line() {
	printf '%s\n' "$*" >> "$SELFTEST_LOG" 2>/dev/null
	printf '%s\n' "$*"
	if [ -c /dev/tty0 ]; then
		printf '%s\n' "$*" > /dev/tty0 2>/dev/null
	fi
	printf '<6>a71-selftest: %s\n' "$*" > /dev/kmsg 2>/dev/null
}

show_tail() {
	pat=$1

	log_line "   dmesg tail (last 10 lines):"
	out=$(dmesg 2>/dev/null | grep -vi 'a71-selftest:' | grep -iE "$pat" | tail -n 10)
	if [ -z "$out" ]; then
		out=$(dmesg 2>/dev/null | grep -vi 'a71-selftest:' | tail -n 10)
	fi
	if [ -z "$out" ]; then
		log_line "   | (no dmesg output)"
		return
	fi
	printf '%s\n' "$out" | while IFS= read -r line; do
		log_line "   | $line"
	done
}

t_pass() {
	SELFTEST_PASS=$((SELFTEST_PASS + 1))
	log_line "✅ $1: $2"
}

t_warn() {
	SELFTEST_WARN=$((SELFTEST_WARN + 1))
	log_line "⚠️ $1: $2"
}

t_fail() {
	SELFTEST_FAIL=$((SELFTEST_FAIL + 1))
	log_line "🚫 $1: $2"
	if [ -n "$3" ]; then
		show_tail "$3"
	fi
}

driver_has_dev() {
	drv=$1
	bus=${2:-platform}
	for x in /sys/bus/$bus/drivers/$drv/*; do
		[ -e "$x/driver" ] && return 0
	done
	return 1
}

driver_first_dev() {
	drv=$1
	bus=${2:-platform}
	for x in /sys/bus/$bus/drivers/$drv/*; do
		[ -e "$x/driver" ] && {
			printf '%s\n' "${x##*/}"
			return 0
		}
	done
	return 1
}

input_names() {
	for f in /sys/class/input/input*/name; do
		[ -r "$f" ] && cat "$f" 2>/dev/null
	done
}

input_has() {
	input_names | grep -qiE "$1"
}

rproc_dir() {
	for d in /sys/class/remoteproc/remoteproc*; do
		[ -r "$d/name" ] || continue
		[ "$(cat "$d/name" 2>/dev/null)" = "$1" ] && {
			printf '%s\n' "$d"
			return 0
		}
	done
	return 1
}

mount_stock_fw() {
	FW_MOUNTS=""
	mkdir -p /mnt/fw0 /mnt/fw1

	# Reuse mounts from an earlier run (USB shell re-run).
	for mnt in /mnt/fw0 /mnt/fw1; do
		if grep -q " $mnt " /proc/mounts 2>/dev/null; then
			[ -d "$mnt/image" ] && FW_MOUNTS="$FW_MOUNTS $mnt"
		fi
	done
	[ -n "$FW_MOUNTS" ] && return 0

	for pair in /dev/sda17:/mnt/fw0 /dev/sda18:/mnt/fw1; do
		dev=${pair%%:*}
		mnt=${pair#*:}
		[ -b "$dev" ] || continue
		grep -q " $mnt " /proc/mounts 2>/dev/null && continue
		mount -t vfat -o ro "$dev" "$mnt" 2>/dev/null || continue
		if [ -d "$mnt/image" ]; then
			FW_MOUNTS="$FW_MOUNTS $mnt"
		else
			umount "$mnt" 2>/dev/null
		fi
	done
	[ -n "$FW_MOUNTS" ] && return 0

	n=0
	for dev in /dev/sda[0-9]*; do
		[ -b "$dev" ] || continue
		info=$(blkid "$dev" 2>/dev/null)
		case "$info" in
		*TYPE=\"vfat\"*|*TYPE=vfat*) ;;
		*) continue ;;
		esac
		mnt="/mnt/fwscan$n"
		mkdir -p "$mnt"
		mount -t vfat -o ro "$dev" "$mnt" 2>/dev/null || {
			rmdir "$mnt" 2>/dev/null
			continue
		}
		if [ -d "$mnt/image" ]; then
			FW_MOUNTS="$FW_MOUNTS $mnt"
			n=$((n + 1))
		else
			umount "$mnt" 2>/dev/null
			rmdir "$mnt" 2>/dev/null
		fi
		[ "$n" -ge 2 ] && break
	done
}

mount_rootfs() {
	ROOT_MOUNTED=0
	ROOT_DEV=""
	mkdir -p /mnt/root
	seen=""

	if grep -q ' /mnt/root ' /proc/mounts 2>/dev/null; then
		ROOT_MOUNTED=1
		ROOT_DEV="already-mounted"
		return 0
	fi

	for dev in /dev/sda32 /dev/sda31 /dev/sda30 /dev/sda29 /dev/sda28 \
		/dev/sda25 /dev/sda[0-9]* /dev/mmcblk0p*; do
		[ -b "$dev" ] || continue
		case " $seen " in *" $dev "*) continue ;; esac
		seen="$seen $dev"
		magic=$(dd if="$dev" bs=1 skip=1080 count=2 2>/dev/null | od -An -tx1 | tr -d ' \n')
		[ "$magic" = "53ef" ] || continue
		mount -t ext4 -o ro,noload "$dev" /mnt/root 2>/dev/null || continue
		if [ -d /mnt/root/usr/lib/firmware ] || [ -d /mnt/root/lib/firmware ] ||
			[ -e /mnt/root/sbin/init ]; then
			ROOT_MOUNTED=1
			ROOT_DEV=$dev
			return 0
		fi
		umount /mnt/root 2>/dev/null
	done
	return 1
}

build_fw_sources() {
	FW_SOURCES=""
	for base in /lib/firmware /lib/firmware/qcom/sm7150/samsung/a71; do
		[ -d "$base" ] && FW_SOURCES="$FW_SOURCES $base"
	done
	for m in $FW_MOUNTS; do
		for sub in "$m/image" "$m" "$m/image/qcom/sm7150/samsung/a71"; do
			[ -d "$sub" ] && FW_SOURCES="$FW_SOURCES $sub"
		done
	done
	if [ "$ROOT_MOUNTED" = 1 ]; then
		for base in /mnt/root/usr/lib/firmware /mnt/root/lib/firmware \
			/mnt/root/usr/local/lib/firmware /mnt/root/vendor/firmware; do
			[ -d "$base" ] || continue
			FW_SOURCES="$FW_SOURCES $base $base/qcom/sm7150/samsung/a71"
		done
	fi
}

install_fw_set() {
	set_name=$1

	for src in $FW_SOURCES; do
		if [ -f "$src/$set_name.mdt" ] || [ -f "$src/$set_name.elf" ]; then
			for f in "$src/$set_name".*; do
				[ -f "$f" ] || continue
				case "$f" in *.tar) continue ;; esac
				b=${f##*/}
				if [ ! -e "$FW_TARGET/$b" ]; then
					cp -f "$f" "$FW_TARGET/$b" 2>/dev/null
				fi
				# Older A71 DTBs use flat firmware names; keep both
				# layouts available without duplicating the data.
				if [ ! -e "/lib/firmware/$b" ]; then
					ln "$FW_TARGET/$b" "/lib/firmware/$b" 2>/dev/null ||
						ln -s "qcom/sm7150/samsung/a71/$b" "/lib/firmware/$b" 2>/dev/null
				fi
			done
			if [ "$set_name" = "a615_zap" ]; then
				for f in "$FW_TARGET"/a615_zap.*; do
					[ -f "$f" ] || continue
					b=${f##*/}
					[ -e "/lib/firmware/qcom/$b" ] ||
						ln "$f" "/lib/firmware/qcom/$b" 2>/dev/null ||
						ln -s "sm7150/samsung/a71/$b" "/lib/firmware/qcom/$b" 2>/dev/null
				done
			fi
			return 0
		fi
	done
	return 1
}

prepare_firmware() {
	mkdir -p "$FW_TARGET"
	mount_rootfs
	mount_stock_fw
	build_fw_sources

	for set_name in adsp cdsp modem a615_zap ipa_fws; do
		install_fw_set "$set_name" || true
	done
}

retry_unbound() {
	for bus in platform i2c spi serdev soundwire mmc; do
		[ -e "/sys/bus/$bus/drivers_probe" ] || continue
		for d in /sys/bus/$bus/devices/*; do
			[ -e "$d" ] || continue
			[ -e "$d/driver" ] && continue
			n=${d##*/}
			printf '%s\n' "$n" > "/sys/bus/$bus/drivers_probe" 2>/dev/null
		done
	done
}

rproc_wait() {
	name=$1
	max=$2
	d=$(rproc_dir "$name") || {
		RPROC_RESULT="no remoteproc instance"
		return 1
	}
	st=$(cat "$d/state" 2>/dev/null)
	if [ "$st" = "offline" ]; then
		printf 'start\n' > "$d/state" 2>/dev/null
	fi
	i=0
	while [ "$i" -lt "$max" ]; do
		st=$(cat "$d/state" 2>/dev/null)
		if [ "$st" = "running" ]; then
			RPROC_RESULT="$(cat "$d/name" 2>/dev/null) $d state=running"
			return 0
		fi
		i=$((i + 1))
		sleep 1
	done
	RPROC_RESULT="$(cat "$d/name" 2>/dev/null) $d state=${st:-unknown}"
	return 1
}

test_firmware() {
	missing=""
	for f in \
		qcom/sm7150/samsung/a71/adsp.mdt \
		qcom/sm7150/samsung/a71/cdsp.mdt \
		qcom/sm7150/samsung/a71/modem.mdt \
		qcom/sm7150/samsung/a71/a615_zap.mdt \
		qcom/sm7150/samsung/a71/ipa_fws.elf \
		qcom/venus-5.4/venus.mbn \
		ath10k/WCN3990/hw1.0/firmware-5.bin \
		ath10k/WCN3990/hw1.0/board-2.bin \
		qca/crbtfw32.tlv qca/crnv32.bin; do
		[ -r "/lib/firmware/$f" ] || missing="$missing $f"
	done
	if [ -z "$missing" ]; then
		t_pass "firmware" "all required firmware files present"
	else
		t_fail "firmware" "missing:$missing" "firmware|request_firmware"
	fi
}

test_clocks_regulators() {
	regs=$(ls -d /sys/class/regulator/regulator.* 2>/dev/null | wc -l)
	clks=0
	[ -r /sys/kernel/debug/clk/clk_summary ] && clks=$(wc -l < /sys/kernel/debug/clk/clk_summary 2>/dev/null)
	clks=${clks:-0}
	if [ "$regs" -ge 20 ] && [ "$clks" -ge 10 ]; then
		t_pass "clocks/regulators" "$clks clk_summary lines, $regs regulators"
	else
		t_fail "clocks/regulators" "clk_summary=$clks regulators=$regs" "clk|rpmh|regulator|spmi|pm6150"
	fi
}

test_cpufreq() {
	if driver_has_dev qcom-cpufreq-hw platform; then
		cur=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null)
		if [ -n "$cur" ]; then
			t_pass "cpufreq/OSM" "cpu0 ${cur} kHz"
		else
			t_fail "cpufreq/OSM" "driver bound but scaling_cur_freq unreadable" "cpufreq|osm|cpucc"
		fi
	else
		t_fail "cpufreq/OSM" "qcom-cpufreq-hw not bound" "cpufreq|osm|cpucc"
	fi
}

test_thermal() {
	total=0
	ok=0
	bad=""
	for z in /sys/class/thermal/thermal_zone*; do
		[ -e "$z/type" ] || continue
		total=$((total + 1))
		name=$(cat "$z/type" 2>/dev/null)
		val=$(cat "$z/temp" 2>/dev/null)
		case "$val" in
		''|*[!0-9-]*)
			bad="$bad ${name:-${z##*/}}(raw:$val)"
			continue
			;;
		esac
		if [ "$val" -ge -50000 ] && [ "$val" -le 200000 ]; then
			ok=$((ok + 1))
		else
			bad="$bad ${name:-${z##*/}}($val)"
		fi
	done
	if [ "$total" -ge 15 ] && [ "$ok" -eq "$total" ]; then
		t_pass "thermal/TSENS" "$total zones readable"
	else
		t_fail "thermal/TSENS" "zones=$total readable=$ok bad:$bad" "tsens|thermal|pm6150|adc|lmh"
	fi
}

test_bcl() {
	count=0
	bad=""
	for z in /sys/class/thermal/thermal_zone*; do
		[ -e "$z/type" ] || continue
		t=$(cat "$z/type" 2>/dev/null)
		case "$t" in
		pm6150-ibat*|pm6150-vbat*|pm6150l-vph*|pm6150-bcl*|pm6150l-bcl*|soc)
			count=$((count + 1))
			v=$(cat "$z/temp" 2>/dev/null)
			[ -n "$v" ] || bad="$bad $t"
			;;
		esac
	done
	if [ "$count" -ge 15 ] && [ -z "$bad" ]; then
		t_pass "BCL" "$count battery-limit zones readable"
	else
		t_fail "BCL" "zones=$count bad:$bad" "bcl|pm6150|battery"
	fi
}

test_pmic_adc() {
	count=0
	names=""
	for d in /sys/bus/iio/devices/iio:device*; do
		[ -r "$d/name" ] || continue
		count=$((count + 1))
		names="$names $(cat "$d/name" 2>/dev/null)"
	done
	if [ "$count" -ge 1 ]; then
		t_pass "PMIC ADC" "$count IIO device(s):$names"
	else
		t_fail "PMIC ADC" "no IIO ADC devices" "adc|spmi|vadc|pm6150|iio"
	fi
}

test_rtc() {
	name=$(cat /sys/class/rtc/rtc0/name 2>/dev/null)
	epoch=$(cat /sys/class/rtc/rtc0/since_epoch 2>/dev/null)
	if [ -n "$name" ] && [ -n "$epoch" ]; then
		t_pass "RTC" "$name since_epoch=$epoch"
	else
		t_fail "RTC" "rtc0 unavailable" "rtc|pm8xxx|pm6150|qcom"
	fi
}

test_watchdog() {
	if [ -c /dev/watchdog0 ] || [ -c /dev/watchdog ]; then
		t_pass "watchdog" "/dev/watchdog0 present"
	else
		t_fail "watchdog" "no watchdog device node" "wdt|watchdog|qcom"
	fi
}

test_ufs() {
	if [ -b /dev/sda ] && [ -r /sys/block/sda/size ]; then
		sz=$(cat /sys/block/sda/size 2>/dev/null)
		if driver_has_dev ufshcd-qcom platform && driver_has_dev qcom-qmp-ufs-phy platform; then
			t_pass "UFS" "sda size=$sz sectors, host+PHY bound"
		else
			t_fail "UFS" "block device present, host/PHY driver missing" "ufs|ufshcd|qmp|phy"
		fi
	else
		t_fail "UFS" "no /dev/sda block device" "ufs|ufshcd|qmp|phy"
	fi
}

test_sdcard() {
	ctrl=0
	hosts=0
	card=""
	driver_has_dev sdhci_msm platform && ctrl=1
	for h in /sys/class/mmc_host/mmc*; do
		[ -d "$h" ] && hosts=$((hosts + 1))
	done
	for b in /sys/block/mmcblk*; do
		[ -e "$b" ] && card=${b##*/}
	done
	if [ "$ctrl" = 1 ] || [ "$hosts" -gt 0 ]; then
		if [ -n "$card" ]; then
			t_pass "SD card" "controller bound, card $card detected"
		else
			t_pass "SD card" "controller bound (no card inserted)"
		fi
	else
		t_fail "SD card" "sdhci_msm not bound" "sdhci|mmc|sdcc"
	fi
}

test_qce() {
	if driver_has_dev qcrypto platform; then
		t_pass "QCE crypto" "qcrypto bound to $(driver_first_dev qcrypto platform)"
	else
		t_fail "QCE crypto" "qcrypto driver not bound" "qce|crypto|cryptobam|bam"
	fi
}

test_ice() {
	if driver_has_dev qcom-ice platform; then
		t_pass "UFS inline crypto" "qcom-ice bound to $(driver_first_dev qcom-ice platform)"
	else
		t_fail "UFS inline crypto" "qcom-ice not bound" "ice|crypto|ufs"
	fi
}

test_display() {
	conn=""
	bl=""
	for f in /sys/class/drm/card*-DSI-*/status; do
		[ -r "$f" ] && conn="$conn ${f##*/}=$(cat "$f" 2>/dev/null)"
	done
	for b in /sys/class/backlight/*; do
		[ -d "$b" ] && bl="$bl ${b##*/}"
	done
	if printf '%s' "$conn" | grep -q 'connected'; then
		if [ -n "$bl" ]; then
			t_pass "display (DPU/DSI/panel)" "$conn; backlight:$bl"
		else
			t_fail "display (DPU/DSI/panel)" "DSI connected but backlight missing" "drm|dsi|panel|s6e3fa9|mdss|dpu|backlight"
		fi
	else
		t_fail "display (DPU/DSI/panel)" "no connected DSI connector ($conn)" "drm|dsi|panel|s6e3fa9|mdss|dpu|backlight"
	fi
}

test_touch() {
	if input_has 's6sy761'; then
		t_pass "touchscreen" "s6sy761 input device present"
	else
		t_fail "touchscreen" "s6sy761 input device missing" "s6sy761|s6sy|touch|i2c"
	fi
}

test_gpu() {
	if driver_has_dev adreno platform; then
		dev=$(driver_first_dev adreno platform)
		t_pass "GPU" "adreno bound to $dev"
	else
		t_fail "GPU" "adreno driver not bound" "adreno|gpu|a6xx|gmu|zap|msm"
	fi
}

test_venus() {
	if driver_has_dev qcom-venus platform; then
		t_pass "video (Venus)" "qcom-venus bound to $(driver_first_dev qcom-venus platform)"
	else
		t_fail "video (Venus)" "qcom-venus driver not bound" "venus|video|firmware"
	fi
}

test_usb() {
	udc=$(ls /sys/class/udc 2>/dev/null | head -n 1)
	dwc3=0
	phy=0
	driver_has_dev dwc3 platform && dwc3=1
	driver_has_dev qcom-qusb2-phy platform && phy=1
	if [ -n "$udc" ] && [ "$dwc3" = 1 ] && [ "$phy" = 1 ]; then
		t_pass "USB (DWC3/QUSB2)" "udc=$udc"
	else
		t_fail "USB (DWC3/QUSB2)" "udc=${udc:-none} dwc3=$dwc3 qusb2=$phy" "dwc3|usb|qusb|phy|udc"
	fi
}

test_typec() {
	ports=0
	for p in /sys/class/typec/port*; do
		[ -d "$p" ] && ports=$((ports + 1))
	done
	if [ "$ports" -gt 0 ]; then
		t_pass "USB Type-C" "$ports typec port(s)"
	else
		t_fail "USB Type-C" "no /sys/class/typec/port" "typec|tcpm|pm6150|usbpd|s2mu106"
	fi
}

test_charger() {
	if [ -d /sys/class/power_supply/s2mu106-charger ]; then
		st=$(cat /sys/class/power_supply/s2mu106-charger/status 2>/dev/null)
		ue=$(cat /sys/class/power_supply/s2mu106-charger/uevent 2>/dev/null)
		if [ -n "$ue" ]; then
			t_pass "charger (S2MU106)" "status=${st:-unknown}"
		else
			t_fail "charger (S2MU106)" "power_supply present but uevent unreadable" "s2mu106|charger|i2c|mfd"
		fi
	else
		t_fail "charger (S2MU106)" "s2mu106-charger power_supply missing" "s2mu106|charger|i2c|mfd"
	fi
}

test_fuelgauge() {
	if [ -d /sys/class/power_supply/s2mu106-fuelgauge ]; then
		cap=$(cat /sys/class/power_supply/s2mu106-fuelgauge/capacity 2>/dev/null)
		temp=$(cat /sys/class/power_supply/s2mu106-fuelgauge/temp 2>/dev/null)
		volt=$(cat /sys/class/power_supply/s2mu106-fuelgauge/voltage_now 2>/dev/null)
		case "$cap" in
		''|*[!0-9]*)
			t_fail "fuel gauge (S2MU106)" "capacity='$cap' temp='$temp' volt='$volt'" "s2mu106|fuelgauge|i2c|monout"
			return
			;;
		esac
		if [ -n "$temp" ] && [ -n "$volt" ]; then
			t_pass "fuel gauge (S2MU106)" "capacity=${cap}% temp=${temp} voltage=${volt}uV"
		else
			t_fail "fuel gauge (S2MU106)" "capacity=${cap} temp='$temp' voltage='$volt'" "s2mu106|fuelgauge|i2c|monout"
		fi
	else
		t_fail "fuel gauge (S2MU106)" "s2mu106-fuelgauge power_supply missing" "s2mu106|fuelgauge|i2c"
	fi
}

test_battery() {
	if [ -d /sys/class/power_supply/battery ]; then
		cap=$(cat /sys/class/power_supply/battery/capacity 2>/dev/null)
		temp=$(cat /sys/class/power_supply/battery/temp 2>/dev/null)
		if [ -n "$cap" ] && [ -n "$temp" ]; then
			t_pass "battery hub (sec-battery)" "capacity=$cap% temp=$temp deciC"
		else
			t_fail "battery hub (sec-battery)" "capacity='$cap' temp='$temp'" "battery|sec-battery|fuelgauge|adc|pm6150"
		fi
	else
		t_fail "battery hub (sec-battery)" "battery power_supply missing" "battery|sec-battery|fuelgauge|adc"
	fi
}

test_vibrator() {
	if input_has 'pm8xxx_vib_ffmemless|vibrator' || driver_has_dev pm8xxx-vib platform; then
		t_pass "vibrator" "pm8xxx-vib bound"
	else
		t_fail "vibrator" "pm8xxx-vib driver/input missing" "vib|pm6150|regulator|ff"
	fi
}

test_leds() {
	names=""
	for l in /sys/class/leds/*; do
		[ -d "$l" ] || continue
		n=${l##*/}
		case "$n" in
		*flash*|*torch*) names="$names $n" ;;
		esac
	done
	if [ -n "$names" ]; then
		t_pass "camera flash/torch LED" "$names"
	else
		t_fail "camera flash/torch LED" "no flash/torch LED class device" "led|flash|s2mu106|pm6150|fled"
	fi
}

test_modem() {
	if rproc_wait modem 8; then
		t_pass "modem (MPSS)" "$RPROC_RESULT"
	else
		t_fail "modem (MPSS)" "$RPROC_RESULT" "modem|mpss|q6v5|pas|remoteproc|mdt|smp2p"
	fi
}

test_adsp() {
	if rproc_wait adsp 6; then
		t_pass "ADSP (LPASS)" "$RPROC_RESULT"
	else
		t_fail "ADSP (LPASS)" "$RPROC_RESULT" "adsp|lpass|q6v5|pas|remoteproc|mdt"
	fi
}

test_cdsp() {
	if rproc_wait cdsp 6; then
		t_pass "CDSP" "$RPROC_RESULT"
	else
		t_fail "CDSP" "$RPROC_RESULT" "cdsp|q6v5|pas|remoteproc|mdt"
	fi
}

test_ipa() {
	if driver_has_dev ipa platform; then
		t_pass "IPA" "ipa bound to $(driver_first_dev ipa platform)"
	else
		t_fail "IPA" "ipa driver not bound" "ipa|gsi|qrtr|qmi|smem|smp2p"
	fi
}

test_wifi() {
	wifi_drv=0
	netdev=""
	driver_has_dev ath10k_snoc platform && wifi_drv=1
	for n in /sys/class/net/wlan*; do
		[ -e "$n" ] && netdev="$netdev ${n##*/}"
	done
	if [ "$wifi_drv" = 1 ] && [ -n "$netdev" ]; then
		t_pass "WiFi (WCN3990)" "ath10k_snoc bound, netdev:$netdev"
	else
		t_fail "WiFi (WCN3990)" "ath10k_snoc=$wifi_drv netdev=${netdev:-none}" "ath10k|wcn|wlan|wifi|qmi|wlfw|smmu"
	fi
}

test_bluetooth() {
	if [ -d /sys/class/bluetooth/hci0 ]; then
		t_pass "Bluetooth (WCN3990)" "hci0 present"
	else
		t_fail "Bluetooth (WCN3990)" "no hci0" "hci|qca|bluetooth|serdev|uart"
	fi
}

test_nfc() {
	if driver_has_dev nxp-nci_i2c i2c; then
		t_pass "NFC (PN547)" "nxp-nci_i2c bound to $(driver_first_dev nxp-nci_i2c i2c)"
	else
		t_fail "NFC (PN547)" "nxp-nci_i2c not bound" "nfc|nci|pn547|nxp|i2c"
	fi
}

test_ese() {
	if driver_has_dev p61 spi; then
		t_pass "eSE (PN61)" "p61 SPI driver bound to $(driver_first_dev p61 spi)"
	else
		t_fail "eSE (PN61)" "p61 SPI driver not bound" "p61|ese|spi|nfc"
	fi
}

test_audio_card() {
	card=""
	for c in /sys/class/sound/card[0-9]*; do
		[ -d "$c" ] && card="$card ${c##*/}"
	done
	if [ -n "$card" ]; then
		t_pass "audio (Q6DSP sound card)" "ALSA card:$card"
	else
		t_fail "audio (Q6DSP sound card)" "no ALSA sound card registered" "snd|asoc|q6|lpass|apr|wcd|tas2562|sm8250|audio"
	fi
}

test_tas2562() {
	if driver_has_dev tas2562 i2c; then
		t_pass "speaker amp (TAS2562)" "i2c driver bound to $(driver_first_dev tas2562 i2c)"
	else
		t_fail "speaker amp (TAS2562)" "tas2562 i2c driver not bound" "tas2562|i2c|speaker|amp|sdz"
	fi
}

test_wcd937x() {
	swr=0
	codec=0
	driver_has_dev wcd9370-codec soundwire && swr=1
	driver_has_dev wcd937x_codec platform && codec=1
	if [ "$swr" = 1 ] && [ "$codec" = 1 ]; then
		t_pass "codec (WCD937x)" "soundwire and platform codec bound"
	else
		t_fail "codec (WCD937x)" "soundwire=$swr codec=$codec" "wcd|soundwire|swr|codec|lpass|sdw"
	fi
}

test_camera() {
	cam=0
	cci=0
	main=0
	uw=0
	front=0
	driver_has_dev qcom-camss platform && cam=1
	driver_has_dev i2c-qcom-cci platform && cci=1
	driver_has_dev s5kgw1 i2c && main=1
	driver_has_dev hi1336 i2c && uw=1
	driver_has_dev imx616 i2c && front=1
	if [ "$cam" = 1 ] && [ "$cci" = 1 ] && [ "$main" = 1 ] &&
		[ "$uw" = 1 ] && [ "$front" = 1 ]; then
		t_warn "camera (CAMSS/3 sensors)" "all drivers probed; capture stream is not implemented in mainline drivers"
	else
		t_fail "camera (CAMSS/3 sensors)" "camss=$cam cci=$cci main=$main uw=$uw front=$front" "camss|cam_cci|s5kgw1|hi1336|imx616|camcc|csi|cci|vfe"
	fi
}

test_grip() {
	n=0
	for f in /sys/class/input/input*/name; do
		[ -r "$f" ] || continue
		case "$(cat "$f" 2>/dev/null)" in
		grip_sensor*) n=$((n + 1)) ;;
		esac
	done
	if [ "$n" -ge 2 ]; then
		t_pass "grip sensors (A96T356)" "$n grip_sensor input devices"
	else
		t_fail "grip sensors (A96T356)" "found $n grip_sensor input devices (expected 2)" "a96|grip|i2c|sar"
	fi
}

test_keys_hall() {
	hall=0
	keys=0
	for f in /sys/class/input/input*/name; do
		[ -r "$f" ] || continue
		n=$(cat "$f" 2>/dev/null)
		case "$n" in
		*Hall*|*hall*) hall=1 ;;
		esac
		case "$n" in
		*pm8941_pwrkey*|*pm8941_resin*|*gpio_keys*|*gpio-keys*|*volume*) keys=1 ;;
		esac
	done
	if [ "$hall" = 1 ] && [ "$keys" = 1 ]; then
		t_pass "keys/hall sensors" "hall and key input devices present"
	else
		t_fail "keys/hall sensors" "hall=$hall keys=$keys" "gpio|key|hall|pwrkey|resin|input"
	fi
}

test_fingerprint() {
	if driver_has_dev et713 spi; then
		t_pass "fingerprint (ET713)" "et713 SPI driver bound"
	else
		t_warn "fingerprint (ET713)" "disabled in DTS (SPI probe stalls boot; enable after SPI fix)"
	fi
}

test_adsp_sensors() {
	if [ -e /dev/fastrpc-adsp ] || [ -e /dev/fastrpc-adsp-secure ]; then
		t_pass "motion/light sensors" "ADSP FastRPC node present (SSC via userspace hexagonrpcd)"
	else
		t_warn "motion/light sensors" "ADSP FastRPC node missing; sensors need /dev/fastrpc-adsp and hexagonrpcd"
	fi
}

test_mst() {
	t_warn "MST" "no mainline kernel driver (DT/TZ waveform only)"
}

run_tests() {
	: > "$SELFTEST_LOG"
	SELFTEST_PASS=0
	SELFTEST_FAIL=0
	SELFTEST_WARN=0

	log_line "A71 hardware self-test"
	log_line "firmware sources:${FW_SOURCES:- none}"
	if [ -n "$FW_MOUNTS" ]; then
		log_line "stock firmware mounts:$FW_MOUNTS"
	fi
	if [ "$ROOT_MOUNTED" = 1 ]; then
		log_line "rootfs mounted read-only: $ROOT_DEV"
	else
		log_line "rootfs: not mounted (firmware from initramfs/stock partitions)"
	fi

	test_firmware
	test_clocks_regulators
	test_cpufreq
	test_thermal
	test_bcl
	test_pmic_adc
	test_rtc
	test_watchdog
	test_ufs
	test_sdcard
	test_qce
	test_ice
	test_display
	test_touch
	test_gpu
	test_venus
	test_usb
	test_typec
	test_charger
	test_fuelgauge
	test_battery
	test_vibrator
	test_leds
	test_modem
	test_adsp
	test_cdsp
	test_ipa
	test_wifi
	test_bluetooth
	test_nfc
	test_ese
	test_audio_card
	test_tas2562
	test_wcd937x
	test_camera
	test_grip
	test_keys_hall
	test_fingerprint
	test_adsp_sensors
	test_mst

	total=$((SELFTEST_PASS + SELFTEST_FAIL + SELFTEST_WARN))
	log_line "summary: $SELFTEST_PASS passed, $SELFTEST_FAIL failed, $SELFTEST_WARN warnings ($total checks)"
}

selftest_main() {
	if [ ! -d /sys/kernel/debug/clk ]; then
		mount -t debugfs debugfs /sys/kernel/debug 2>/dev/null
	fi
	prepare_firmware
	retry_unbound
	sleep 1
	retry_unbound
	sleep 1

	run_tests
}

if [ -z "$SELFTEST_SOURCED" ]; then
	selftest_main
fi
