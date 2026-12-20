################################################################################
#
# analogascention
#
################################################################################

# AnalogAscention is its own project: https://github.com/abdukir/AnalogAscention
# A release carries the files this package needs as assets: the source
# (analogascention-VERSION.tar.gz, made by git archive) and the analog radio
# images (analogascention.img, the standard path's, and its DMA-stream variants
# analogascention-dmadiv.img, the default sample path's, and
# analogascention-dmawide.img, and the two-antenna pair stream's
# analogascention-dmafuse.img, from 0.1.0-beta10 on; built by firmware/build.sh from Open8030 and a
# patch, with Open8030's own RISC-V toolchain: they are not in the source
# tree). All are checked against analogascention.hash. A new release changes the
# version line below and the hash file, nothing else (docs/RELEASING.md).
#
# To build a local checkout instead, without any download:
# ANALOGASCENTION_OVERRIDE_SRCDIR=/path/to/AnalogAscention (in local.mk or on the
# make command line); run firmware/build.sh in that checkout first, so that it
# holds firmware/analogascention.img.
ANALOGASCENTION_VERSION ?= 0.1.0-beta10
ANALOGASCENTION_SITE ?= https://github.com/abdukir/AnalogAscention/releases/download/v$(ANALOGASCENTION_VERSION)
ANALOGASCENTION_LICENSE = GPL-3.0-or-later, GPL-2.0-or-later (radio link client), OFL-1.1 (font), MIT or Public Domain (stb_truetype)
ANALOGASCENTION_LICENSE_FILES = LICENSE ui/font/OFL-ChakraPetch.txt ui/third_party/LICENSE-stb.txt

# The receiver's default sample path is DMA: the radio image's DMA stream with
# antenna diversity (analogascention-dmadiv.img, from
# firmware/open8030-analog-dmadiv.patch: STREAM mode 59, the antenna chosen per
# line). The release also carries the 16 MHz DMA stream of antenna A alone
# (analogascention-dmawide.img, firmware/open8030-analog-dmawide.patch: mode
# 43), which the receiver takes when the first is missing. Without either the
# receiver runs the standard path on analogascention.img, which is also its
# fallback when DMA fails and a choice in its menu (SIGNAL > Sample path). A
# release before 0.1.0-beta5 has no dmadiv asset: set
# ANALOGASCENTION_NO_DMADIV=y for one. A local checkout has the DMA images only
# if they were built there (firmware/README.md), so there they are optional.
ifeq ($(ANALOGASCENTION_OVERRIDE_SRCDIR),)
# from ANALOGASCENTION_SITE, next to the source
ANALOGASCENTION_EXTRA_DOWNLOADS = analogascention.img analogascention-dmawide.img
ifneq ($(ANALOGASCENTION_NO_DMADIV),y)
ANALOGASCENTION_EXTRA_DOWNLOADS += analogascention-dmadiv.img
endif
# (the pair stream of the menu's Antennas FUSION; a release before 0.1.0-beta10 has no dmafuse asset: set
# ANALOGASCENTION_NO_DMAFUSE=y for one)
ifneq ($(ANALOGASCENTION_NO_DMAFUSE),y)
ANALOGASCENTION_EXTRA_DOWNLOADS += analogascention-dmafuse.img
endif
ANALOGASCENTION_RADIO_IMAGE = $(ANALOGASCENTION_DL_DIR)/analogascention.img
ANALOGASCENTION_RADIO_IMAGE_DMA = $(ANALOGASCENTION_DL_DIR)/analogascention-dmawide.img
ANALOGASCENTION_RADIO_IMAGE_DIV = $(ANALOGASCENTION_DL_DIR)/analogascention-dmadiv.img
ANALOGASCENTION_RADIO_IMAGE_FUSE = $(ANALOGASCENTION_DL_DIR)/analogascention-dmafuse.img
else
ANALOGASCENTION_RADIO_IMAGE = $(@D)/firmware/analogascention.img
ANALOGASCENTION_RADIO_IMAGE_DMA = $(@D)/firmware/analogascention-dmawide.img
ANALOGASCENTION_RADIO_IMAGE_DIV = $(@D)/firmware/analogascention-dmadiv.img
ANALOGASCENTION_RADIO_IMAGE_FUSE = $(@D)/firmware/analogascention-dmafuse.img
endif

ANALOGASCENTION_BOARD = $(call qstrip,$(BR2_PACKAGE_ANALOGASCENTION_BOARD))

# Recording and playback (DVR) need the hardware codec library, Rockchip MPP:
# built in when the system has it, and the application is then linked
# dynamically. Without it the application is static and has no DVR.
ifeq ($(BR2_PACKAGE_ROCKCHIP_MPP),y)
ANALOGASCENTION_DEPENDENCIES += rockchip-mpp
ANALOGASCENTION_MAKE_OPTS += \
	MPP_INC=$(STAGING_DIR)/usr/include/rockchip \
	MPP_LIB=$(STAGING_DIR)/usr/lib
endif

define ANALOGASCENTION_BUILD_CMDS
	$(TARGET_MAKE_ENV) $(MAKE) -C $(@D) \
		CROSS="$(TARGET_CROSS)" \
		CFLAGS="$(TARGET_CFLAGS) -O3 -ffast-math -Wall" \
		BOARD="$(ANALOGASCENTION_BOARD)" \
		$(ANALOGASCENTION_MAKE_OPTS) \
		build/analogascention
endef

# No radio config is installed: analogascention-ctl makes it at each start from
# the box's own (/lib/firmware/bb_config_gnd_open8030.json, which fpvOS's
# open8030 package installs), as its content is the radio vendor's.
define ANALOGASCENTION_INSTALL_TARGET_CMDS
	test -f $(ANALOGASCENTION_RADIO_IMAGE) || \
		{ echo "analogascention: no radio image at $(ANALOGASCENTION_RADIO_IMAGE): run firmware/build.sh in the source tree" >&2; exit 1; }
	$(INSTALL) -D -m 0755 $(@D)/build/analogascention $(TARGET_DIR)/usr/bin/analogascention
	$(INSTALL) -D -m 0755 $(@D)/packaging/fpvos/analogascention-ctl $(TARGET_DIR)/usr/sbin/analogascention-ctl
	$(INSTALL) -D -m 0644 $(ANALOGASCENTION_RADIO_IMAGE) $(TARGET_DIR)/lib/firmware/analogascention.img
	if [ -f $(ANALOGASCENTION_RADIO_IMAGE_DMA) ]; then \
		$(INSTALL) -D -m 0644 $(ANALOGASCENTION_RADIO_IMAGE_DMA) $(TARGET_DIR)/lib/firmware/analogascention-dmawide.img; \
	fi
	if [ -f $(ANALOGASCENTION_RADIO_IMAGE_DIV) ]; then \
		$(INSTALL) -D -m 0644 $(ANALOGASCENTION_RADIO_IMAGE_DIV) $(TARGET_DIR)/lib/firmware/analogascention-dmadiv.img; \
	fi
	if [ -f $(ANALOGASCENTION_RADIO_IMAGE_FUSE) ]; then \
		$(INSTALL) -D -m 0644 $(ANALOGASCENTION_RADIO_IMAGE_FUSE) $(TARGET_DIR)/lib/firmware/analogascention-dmafuse.img; \
	fi
endef

# A test image can ship test settings for the receiver (docs/TESTERS.txt):
# ANALOGASCENTION_TEST_ENV, NAME=VALUE words (in local.mk or on the make command
# line), becomes /etc/analogascention.env, which analogascention-ctl reads at
# each start of the receiver, before the same file on the recordings card: a
# line there still decides. Empty (the default, and what a release has): no
# such file, and one left in the target directory by an earlier build with test
# settings is taken out (Buildroot does not clean the target directory between
# builds: the first 0.1.0-beta8 image had the fast20 test image's file). (The
# fast20 test images had AA_DECODER=fast here; the fast decoder is the default
# since 0.1.0-beta8, AA_DECODER=classic gives the other.)
ifneq ($(strip $(ANALOGASCENTION_TEST_ENV)),)
define ANALOGASCENTION_INSTALL_TEST_ENV
	printf '%s\n' $(ANALOGASCENTION_TEST_ENV) > $(TARGET_DIR)/etc/analogascention.env
endef
else
define ANALOGASCENTION_INSTALL_TEST_ENV
	rm -f $(TARGET_DIR)/etc/analogascention.env
endef
endif
ANALOGASCENTION_POST_INSTALL_TARGET_HOOKS += ANALOGASCENTION_INSTALL_TEST_ENV

# Start-up mode (the receiver's "Start-up: REMEMBER"): after S60ar8030 and
# S70kestrel, see the script.
define ANALOGASCENTION_INSTALL_INIT_SYSV
	$(INSTALL) -D -m 0755 $(@D)/packaging/fpvos/S75analogascention $(TARGET_DIR)/etc/init.d/S75analogascention
endef

$(eval $(generic-package))
