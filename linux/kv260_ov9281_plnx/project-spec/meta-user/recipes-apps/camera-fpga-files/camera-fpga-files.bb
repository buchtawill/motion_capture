#
# Install both FPGA bitstreams (.bit.bin) and their device-tree overlays
# (.dtbo) into /home/root so they can be loaded at runtime with fpgautil
# (apply_camera_overlay.sh [mocap|img_diff]; run_img_diff.sh).
#
# The .bit.bin files in files/ are symlinks to the Vivado project outputs. The
# .dtbo files are pulled from the device-tree recipe's deploy output so they
# always match the build.
#

SUMMARY = "Camera FPGA bitstreams and device-tree overlays for /home/root"
SECTION = "PETALINUX/apps"
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/MIT;md5=0835ade698e0bcf8506ecda2f7b4f302"

SRC_URI  = "file://kv260_ov9281_proj.bit.bin \
            file://kv260_ov9281_img_diff_proj.bit.bin \
            file://apply_camera_overlay.sh \
            file://run_img_diff.sh \
            "

S = "${WORKDIR}"

# The overlay comes out of the device-tree recipe's do_deploy.
do_install[depends] += "device-tree:do_deploy"

DTBO_DIR = "${DEPLOY_DIR_IMAGE}/devicetree"

do_install() {
    install -d ${D}/home/root
    install -m 0644 ${WORKDIR}/kv260_ov9281_proj.bit.bin ${D}/home/root/
    install -m 0644 ${WORKDIR}/kv260_ov9281_img_diff_proj.bit.bin ${D}/home/root/
    install -m 0755 ${WORKDIR}/apply_camera_overlay.sh ${D}/home/root/
    install -m 0755 ${WORKDIR}/run_img_diff.sh ${D}/home/root/
    install -m 0644 ${DTBO_DIR}/mocap-pipeline-overlay.dtbo ${D}/home/root/mocap-pipeline-overlay.dtbo
    install -m 0644 ${DTBO_DIR}/img-diff-overlay.dtbo ${D}/home/root/img-diff-overlay.dtbo
}

FILES:${PN} += "/home/root/kv260_ov9281_proj.bit.bin /home/root/mocap-pipeline-overlay.dtbo /home/root/apply_camera_overlay.sh \
                /home/root/kv260_ov9281_img_diff_proj.bit.bin /home/root/img-diff-overlay.dtbo /home/root/run_img_diff.sh"

# Pure data files, nothing to QA for architecture.
INSANE_SKIP:${PN} += "arch"
