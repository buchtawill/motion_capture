#
# This file is the img-diff-drm recipe.
#

SUMMARY = "Zero-copy HDMI display of the img_diff (frame subtraction) OV9281 video path (DRM/KMS NV12 scanout)"
SECTION = "PETALINUX/apps"
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/MIT;md5=0835ade698e0bcf8506ecda2f7b4f302"

DEPENDS = "mocap-common libdrm"

# pkg-config (via the Makefile) needs pkgconfig-native on the build PATH, and
# libdrm's headers live in ${includedir}/libdrm (xf86drm.h -> <drm.h>).
inherit pkgconfig

SRC_URI = "file://main.cpp \
           file://signals.hpp \
           file://signals.cpp \
           file://drm_display.hpp \
           file://drm_display.cpp \
           file://v4l2_capture.hpp \
           file://v4l2_capture.cpp \
           file://test_pattern.hpp \
           file://test_pattern.cpp \
           file://screen_capture.hpp \
           file://screen_capture.cpp \
           file://Makefile \
		  "

S = "${WORKDIR}"

do_compile() {
	     oe_runmake
}

do_install() {
	     install -d ${D}${bindir}
	     install -m 0755 img-diff-drm ${D}${bindir}
}
