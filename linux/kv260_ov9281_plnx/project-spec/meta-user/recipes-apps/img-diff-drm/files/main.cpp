// img-diff-drm: HDMI display for the KV260 OV9281 pipeline with the img_diff IP
// (sequential frame subtraction: out = max(frame N - frame N-1, 0)) inline
// between the CSI-2 RX and the VDMA.
//
// Display path is identical to mocap-hdmi-drm (DRM-allocated 1920x1080 NV12 luma
// dma-bufs imported by V4L2, atomic page flips, DP hardware CSC for mono) -- see
// that app's main.cpp for the full rationale. Differences:
//   * the PL block is img_diff (AXI4-Lite UIO, NO interrupt) instead of
//     mocap_wrapper; no blob detection / box overlay / watchdog.
//   * an ISP statistics block (isp_math_wrapper, UIO) snoops the stream AHEAD
//     of img_diff, so auto-exposure meters RAW frames even with diff on. Its
//     STATUS is polled (as AutoExposure does); the frame-done IRQ is unused.
//   * the block drops ALL video until STREAM_EN is set, so we program size +
//     DIFF_EN and enable the stream BEFORE VIDIOC_STREAMON, and disable it on
//     exit (including Ctrl-C).
//   * the stats line shows the IP's FRAME_COUNT and decodes/clears its sticky
//     ERROR bits.
//
//   * by default the output alternates: 2 s passthrough, 5 s difference, ...
//     (--normal-secs / --diff-secs); --diff or --no-diff pin one mode. Only
//     DIFF_EN is toggled while streaming; the IP latches it at start of frame,
//     so no frame is half-diffed. The first frame of each diff phase is all
//     zeros (IP behaviour).
//
// Shared modules are symlinked from ../mocap-hdmi-drm/files.

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>
#include <sys/ioctl.h>

#include <mocap/argparse.hpp>
#include <mocap/auto_exposure.hpp>
#include <mocap/img_diff.hpp>
#include <mocap/isp_stats.hpp>
#include <mocap/ov9281_pipeline.hpp>

#include "drm_display.hpp"
#include "screen_capture.hpp"
#include "signals.hpp"
#include "test_pattern.hpp"
#include "v4l2_capture.hpp"

using namespace mocap;

// Last-resort stream shut-off for die()/fail() exit paths (they call exit()).
static ImgDiff *g_diff = nullptr;
static void stop_stream_atexit() {
    if (g_diff)
        g_diff->enable_stream(false);
}

int main(int argc, char *argv[]) {
    prog_name() = "img-diff-drm";
    argparse::ArgumentParser program("img-diff-drm", "1.0");
    program.add_description(
        "HDMI display of the KV260 OV9281 pipeline through the img_diff "
        "frame-subtraction IP (output = max(frame N - frame N-1, 0)). "
        "By default alternates 2 s passthrough / 5 s difference. "
        "Page-flips V4L2 capture buffers onto the DisplayPort via DRM/KMS.");

    program.add_argument("-d", "--device")
        .default_value(std::string("/dev/video0"))
        .help("V4L2 capture device node");
    program.add_argument("--drm")
        .default_value(std::string("/dev/dri/card0"))
        .help("DRM device node");
    program.add_argument("--connector")
        .default_value(std::string("DP-1"))
        .help("DRM connector name (KV260 HDMI enumerates as DP)");
    program.add_argument("--mode")
        .default_value(std::string("1280x800"))
        .help("capture mode (sets width/height): " + sensor_modes_str() +
              ". Displayed top-left in a 1920x1080 black letterbox (no scaler)");
    program.add_argument("-W", "--width")
        .default_value(1280u)
        .scan<'u', unsigned>()
        .help("frame width (ignored if --mode is given)");
    program.add_argument("-H", "--height")
        .default_value(800u)
        .scan<'u', unsigned>()
        .help("frame height (ignored if --mode is given)");
    program.add_argument("-f", "--format")
        .default_value(std::string("GREY"))
        .help("4-char V4L2 pixelformat fourcc (8-bpp mono; GREY)");
    program.add_argument("-b", "--buffers")
        .default_value(5u)
        .scan<'u', unsigned>()
        .help("V4L2 streaming buffer count (>=4; display can hold ~3)");
    program.add_argument("-m", "--media")
        .default_value(std::string("/dev/media0"))
        .help("media controller node");
    program.add_argument("--sensor-entity")
        .default_value(std::string("ov9281"))
        .help("sensor entity name substring");
    program.add_argument("--csi-entity")
        .default_value(std::string("mipi_csi2_rx_subsystem"))
        .help("CSI-RX entity name substring");
    program.add_argument("--mbus-code")
        .default_value(std::string(""))
        .help("override subdev mbus code (hex, e.g. 0x3013)");
    program.add_argument("--fps")
        .default_value(std::string("max"))
        .help("target frame rate: 'max' (default, = --vblank min) or a number");
    program.add_argument("--vblank")
        .default_value(std::string("min"))
        .help("sensor vertical blanking: 'min' (max fps), 'keep', or integer");
    program.add_argument("--trigger")
        .default_value(false)
        .implicit_value(true)
        .help("external hardware trigger: sensor emits one frame per FSIN pulse "
              "(skips --fps/--vblank; 'incoming fps' then = trigger rate)");
    program.add_argument("--exposure")
        .default_value(-1)
        .scan<'i', int>()
        .help("fixed sensor exposure in lines (clamped to range); unset = leave "
              "as-is + report it. In --trigger mode this directly bounds the max "
              "frame rate (shorter = faster). Ignored/overridden by --ae.");
    program.add_argument("--skip-setup")
        .default_value(false)
        .implicit_value(true)
        .help("skip media/subdev configuration (also skips --vblank/--fps)");
    program.add_argument("--ae")
        .default_value(false)
        .implicit_value(true)
        .help("enable auto-exposure control loop. Meters RAW frames with the "
              "ISP block ahead of img_diff, so it works with --diff and "
              "--no-diff (without the ISP: --no-diff only, SW histogram)");
    program.add_argument("--ae-target")
        .default_value(128.0)
        .scan<'g', double>()
        .help("target mean brightness (0-255)");
    program.add_argument("--ae-speed")
        .default_value(0.3)
        .scan<'g', double>()
        .help("convergence speed (0.0-1.0; lower = slower)");
    program.add_argument("--ae-interval")
        .default_value(15)
        .scan<'d', int>()
        .help("frames between control updates");
    program.add_argument("--quiet-stats")
        .default_value(false)
        .implicit_value(true)
        .help("suppress periodic displayed/dropped-frame stats line");
    program.add_argument("--test")
        .default_value(false)
        .implicit_value(true)
        .help("DRM sanity mode: display static grayscale bars via the NV12 "
              "overlay path, no camera/pipeline (isolates DRM from capture)");
    program.add_argument("--diff")
        .default_value(false)
        .implicit_value(true)
        .help("fixed mode: frame subtraction always on (no cycling)");
    program.add_argument("--no-diff")
        .default_value(false)
        .implicit_value(true)
        .help("fixed mode: plain passthrough, no subtraction (no cycling). "
              "Without --diff/--no-diff the output alternates between the two");
    program.add_argument("--normal-secs")
        .default_value(2.0)
        .scan<'g', double>()
        .help("cycle mode: seconds of passthrough per period (> 0)");
    program.add_argument("--diff-secs")
        .default_value(5.0)
        .scan<'g', double>()
        .help("cycle mode: seconds of frame subtraction per period (> 0)");
    program.add_argument("--uio")
        .default_value(std::string("img_diff"))
        .help("UIO device name substring (the DT node name)");

    try {
        program.parse_args(argc, argv);
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n" << program;
        return 1;
    }

    const std::string device = program.get<std::string>("--device");
    const std::string drm_dev = program.get<std::string>("--drm");
    const std::string conn_name = program.get<std::string>("--connector");
    const std::string mode_arg = program.get<std::string>("--mode");
    unsigned width = program.get<unsigned>("--width");
    unsigned height = program.get<unsigned>("--height");
    const uint32_t pixfmt = fourcc(program.get<std::string>("--format"));
    const unsigned nbuf = program.get<unsigned>("--buffers");
    const std::string media_dev = program.get<std::string>("--media");
    const std::string sensor_name = program.get<std::string>("--sensor-entity");
    const std::string csi_name = program.get<std::string>("--csi-entity");
    const std::string mbus_arg = program.get<std::string>("--mbus-code");
    const std::string fps_arg = program.get<std::string>("--fps");
    const std::string vblank_arg = program.get<std::string>("--vblank");
    const bool trigger = program.get<bool>("--trigger");
    const int exposure_arg = program.get<int>("--exposure");
    const bool skip_setup = program.get<bool>("--skip-setup");
    const bool enable_ae = program.get<bool>("--ae");
    const double ae_target = program.get<double>("--ae-target");
    const double ae_speed = program.get<double>("--ae-speed");
    const int ae_interval = program.get<int>("--ae-interval");
    const bool quiet_stats = program.get<bool>("--quiet-stats");
    const bool test_mode = program.get<bool>("--test");
    const bool no_diff = program.get<bool>("--no-diff");
    const bool fixed_diff = program.get<bool>("--diff");
    const bool cycle = !fixed_diff && !no_diff;
    const double normal_secs = program.get<double>("--normal-secs");
    const double diff_secs = program.get<double>("--diff-secs");
    const std::string uio_name = program.get<std::string>("--uio");

    // Auto-exposure is unstable in external-trigger mode: in snapshot-per-pulse
    // mode the exposure register no longer maps to integration time the way the
    // free-run AE loop assumes, so the control loop winds exposure/gain to a rail
    // (all the way to min ~= "off" or max), and the resulting malformed frames can
    // wedge the capture pipeline. Refuse the combination until trigger-mode
    // exposure is properly characterized; use a fixed exposure with --trigger.
    if (fixed_diff && no_diff)
        die("--diff and --no-diff are mutually exclusive");
    // (written so that NaN is rejected too; the upper bound keeps the
    // conversion to clock ticks in range)
    if (!(normal_secs > 0 && normal_secs <= 1e6) ||
        !(diff_secs > 0 && diff_secs <= 1e6))
        die("--normal-secs and --diff-secs must be > 0 (and <= 1e6)");
    if (trigger && enable_ae)
        die("--ae cannot be combined with --trigger (auto-exposure is unstable "
            "in external-trigger mode; run --trigger without --ae and set a "
            "fixed exposure)");

    if (!mode_arg.empty()) {
        const SensorMode *m = find_mode(mode_arg);
        if (!m)
            die("unknown --mode '" + mode_arg + "'; valid: " +
                sensor_modes_str());
        width = m->width;
        height = m->height;
    }

    // --- DRM sanity mode (no camera) ----------------------------------------
    if (test_mode) {
        std::cout << "TEST MODE: DRM NV12 grayscale bars at native 1920x1080 "
                     "(no camera/pipeline).\n";
        return run_test_pattern(drm_dev, conn_name, width, height);
    }
    if (nbuf < 4)
        die("--buffers must be >= 4 (display holds up to 3 in flight)");
    if (pixfmt != V4L2_PIX_FMT_GREY)
        die("img-diff-drm only supports GREY (mono Y8); got '" +
            fourcc_str(pixfmt) + "'");



    std::string sensor_path;
    if (!skip_setup) {
        uint32_t mbus_code;
        if (!mbus_arg.empty()) {
            mbus_code = static_cast<uint32_t>(std::stoul(mbus_arg, nullptr, 0));
        } else {
            mbus_code = fourcc_to_mbus(pixfmt);
            if (!mbus_code)
                die("no default mbus code for '" + fourcc_str(pixfmt) +
                    "'; pass --mbus-code");
        }
        sensor_path = configure_subdevs(media_dev, sensor_name, csi_name,
                                        mbus_code, width, height);

        if (trigger) {
            // External trigger: the FSIN pulse interval sets the frame rate, so
            // the --fps rate programming is skipped. VBLANK is STILL applied --
            // in trigger mode it is the *exposure-ceiling* knob (the driver
            // clamps exposure to VTS = height + vblank). Leaving vblank at the
            // driver default (large VTS, ceiling ~1810) lets AE drive exposure
            // past what a trigger period can integrate, so frames go black and
            // AE runs away to max exp+gain (stuck dark until the FPGA is
            // reloaded). --vblank min bounds the ceiling to a safe range.
            apply_trigger_mode(sensor_path, true);
            apply_vblank(sensor_path, vblank_arg);
        } else if (fps_arg != "max") {
            double target;
            try {
                target = std::stod(fps_arg);
            } catch (...) {
                die("--fps must be 'max' or a number, got '" + fps_arg + "'");
            }
            apply_fps(sensor_path, target, width, height);
        } else {
            apply_vblank(sensor_path, vblank_arg);
        }

        // Fixed exposure, or report-only. After the vblank/trigger setup so the
        // exposure range is settled. Under --ae the loop owns exposure, so we
        // only report (pass -1) instead of fighting it.
        apply_exposure(sensor_path, enable_ae ? -1 : exposure_arg);
    }

    // --- DRM open + output + 1080p NV12 luma ring ---------------------------
    //
    // Open DRM first: the DP video layer is locked to the panel's native size,
    // so we allocate the 1920x1080 luma ring here and hand its dma-bufs to V4L2
    // to DMA into. DISP_W/H is the fixed scanout size; the camera writes a
    // smaller region into the top-left.
    constexpr unsigned DISP_W = 1920, DISP_H = 1080;

    DrmDisplay d;
    d.fd = open(drm_dev.c_str(), O_RDWR | O_CLOEXEC);
    if (d.fd == -1)
        fail("open " + drm_dev);
    if (drmSetMaster(d.fd) != 0)
        fail("drmSetMaster (is a compositor/other KMS client holding it?)");
    d.master = true;
    if (drmSetClientCap(d.fd, DRM_CLIENT_CAP_UNIVERSAL_PLANES, 1) != 0)
        fail("drmSetClientCap UNIVERSAL_PLANES");
    if (drmSetClientCap(d.fd, DRM_CLIENT_CAP_ATOMIC, 1) != 0)
        fail("drmSetClientCap ATOMIC (driver lacks atomic modesetting?)");

    drm_pick_output(d, conn_name, DISP_W, DISP_H);
    drm_pick_plane(d);
    drm_cache_props(d);
    d.saved_crtc = drmModeGetCrtc(d.fd, d.crtc_id); // for restore on exit
    drm_make_chroma(d, DISP_W, DISP_H);

    // The frame ring: nbuf luma buffers (each pre-cleared, exported for V4L2).
    std::vector<LumaSlot> slot(nbuf);
    for (unsigned i = 0; i < nbuf; ++i)
        slot[i] = drm_make_luma_slot(d, DISP_W, DISP_H);
    const uint32_t luma_stride = slot[0].pitch; // hardware stride for V4L2

    // --- V4L2 capture (imports the DRM luma dma-bufs) -----------------------

    V4l2Capture capture = v4l2_open_capture(device, width, height, pixfmt,
                                            luma_stride, DISP_W, DISP_H);
    const int vfd = capture.fd;
    const bool mplane = capture.mplane;
    const auto buf_type = capture.buf_type;
    const unsigned n_planes = capture.n_planes;
    const unsigned gw = capture.width;
    const unsigned gh = capture.height;

    // --- request buffers (DMABUF import) + queue the luma dma-bufs ----------

    v4l2_setup_dmabuf_buffers(capture, slot, nbuf);

    // --- ISP statistics block (RAW frames, ahead of img_diff) ----------------
    //
    // Optional, except for --ae unless --no-diff: the captured buffers are then
    // (at least some of the time) difference images, which cannot be metered.
    std::unique_ptr<IspStats> isp = IspStats::discover();
    if (isp) {
        isp->sw_reset(); // drop results / sticky error left by a previous run
        isp->set_resolution(static_cast<uint16_t>(gw),
                            static_cast<uint16_t>(gh));
    } else {
        if (enable_ae && !no_diff)
            die("--ae with diff frames (cycle mode or --diff) needs the ISP "
                "block (difference frames cannot be metered), and no "
                "isp_math_wrapper UIO device was found; reload the img_diff "
                "bitstream/device tree, use --no-diff, or set --exposure N");
        std::cerr << "warning: no ISP UIO device; "
                  << (enable_ae ? "auto-exposure falls back to the SW histogram"
                                : "no raw-frame statistics")
                  << "\n";
    }

    // --- img_diff block ------------------------------------------------------
    //
    // ORDER MATTERS: program size/mode and set STREAM_EN BEFORE VIDIOC_STREAMON.
    // The block drops all video while STREAM_EN=0, so a missing/unarmed block
    // means no frames ever reach the VDMA. The UIO device is REQUIRED.
    std::unique_ptr<ImgDiff> diff = ImgDiff::discover(uio_name);
    if (!diff)
        die("no img_diff UIO device found (searched /sys/class/uio/*/name for '" +
            uio_name + "'). Is the img_diff bitstream/device tree loaded (and "
            "not the mocap one)? Check 'lsmod | grep uio_pdrv_genirq' and that "
            "the DT node compatible is \"generic-uio\".");
    {
        const uint32_t maxpx = diff->max_pixels();
        const uint64_t npx = uint64_t(gw) * gh;
        if (gw % 4 != 0)
            die("img_diff requires width to be a multiple of 4; got " +
                std::to_string(gw));
        if (npx < 20 || npx > maxpx)
            die("img_diff supports 20 <= width*height <= MAX_PIXELS (" +
                std::to_string(maxpx) + "); got " + std::to_string(gw) + "x" +
                std::to_string(gh) + " = " + std::to_string(npx));
    }
    g_diff = diff.get();
    std::atexit(stop_stream_atexit);
    diff->enable_stream(false);   // known state while (re)programming
    diff->clear_errors();
    diff->set_size(static_cast<uint16_t>(gw), static_cast<uint16_t>(gh));
    bool diff_on = fixed_diff; // cycle mode starts with the normal phase
    diff->set_diff(diff_on);
    diff->enable_stream(true);
    std::cout << "img_diff armed " << gw << "x" << gh << ", ";
    if (cycle)
        std::cout << "alternating " << normal_secs << " s normal / "
                  << diff_secs << " s diff";
    else
        std::cout << "diff " << (diff_on ? "ON" : "OFF");
    std::cout << ", MAX_PIXELS " << diff->max_pixels() << "\n";

    // Start the camera feed now that the img_diff block is configured and streaming enabled.
    int type_int = buf_type;
    if (xioctl(vfd, VIDIOC_STREAMON, &type_int) == -1)
        fail("VIDIOC_STREAMON");

    // --- signals ------------------------------------------------------------

    struct sigaction sa {};
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);


    // --- stdin frame-grab thread --------------------------------------------
    // Watches stdin for Enter and flags g_save_req; the render loop performs the
    // actual save (it owns the on-screen buffer -- see screen_capture.hpp).
    std::thread stdin_mon(stdin_monitor_thread);
    std::cout << "Press Enter to save the current on-screen frame to a raw "
                 "8-bit .gray file in the cwd.\n";

    // --- auto-exposure (optional) -------------------------------------------
    // ISP present: HW histogram of the RAW frames. Otherwise (--no-diff only,
    // enforced above) a SW histogram of the captured buffers.

    std::unique_ptr<AutoExposure> ae;
    if (enable_ae) {
        if (sensor_path.empty())
            die("--ae requires pipeline setup (incompatible with --skip-setup)");
        AEConfig aecfg;
        aecfg.target_mean = ae_target;
        aecfg.speed = ae_speed;
        aecfg.interval = ae_interval;
        ae = AutoExposure::create(sensor_path, aecfg, isp.get());
    }

    // Sensor subdev handle for reporting exposure / gain in the stats line.
    int sensor_fd = -1;
    if (!sensor_path.empty())
        sensor_fd = open(sensor_path.c_str(), O_RDWR | O_CLOEXEC);
    // Last valid raw-frame mean from the ISP (< 0: none yet). Without --ae
    // nothing else starts measurements, so the stats code does.
    double raw_mean = -1.0;
    bool warned_isp_ovfl = false;
    if (isp && !ae)
        isp->start_histogram();

    // --- render loop --------------------------------------------------------
    //
    // Buffer states, tracked by index:
    //   fb_ready   = newest dequeued buffer, not yet scheduled (-1 if none)
    //   fb_pending = buffer committed to an in-flight page flip (-1 if none)
    //   fb_screen  = buffer currently scanned out (-1 until first modeset)
    // A buffer is owned by V4L2 (queued) unless it is one of the three above.

    std::cout << "Displaying on " << conn_name
              << " via DRM/KMS. Ctrl-C to stop.\n";

    int fb_ready = -1, fb_pending = -1, fb_screen = -1;
    bool crtc_set = false;
    bool flip_done = false; // set by the page-flip handler on completion

    // Schedule the newest ready buffer if the display is idle. The first frame
    // does a blocking atomic modeset; subsequent frames are non-blocking atomic
    // plane flips that fire a page-flip event on scanout completion.
    auto try_schedule = [&]() {
        if (fb_pending != -1 || fb_ready == -1)
            return;
        if (!crtc_set) {
            drm_atomic_modeset(d, slot[fb_ready].fb_id);
            crtc_set = true;
            fb_screen = fb_ready; // modeset is immediate, no flip event
            fb_ready = -1;
        } else {
            drmModeAtomicReq *req = drmModeAtomicAlloc();
            drmModeAtomicAddProperty(req, d.plane_id, d.pp.fb_id,
                                     slot[fb_ready].fb_id);
            int r = drmModeAtomicCommit(
                d.fd, req,
                DRM_MODE_ATOMIC_NONBLOCK | DRM_MODE_PAGE_FLIP_EVENT,
                &flip_done);
            drmModeAtomicFree(req);
            if (r != 0)
                fail("drmModeAtomicCommit (flip)");
            fb_pending = fb_ready;
            fb_ready = -1;
        }
    };

    // Non-capturing (function-pointer-compatible) flip handler: sets the bool
    // pointed to by the user_data we passed to drmModePageFlip.
    drmEventContext evctx{};
    evctx.version = DRM_EVENT_CONTEXT_VERSION;
    evctx.page_flip_handler =
        [](int, unsigned, unsigned, unsigned, void *user) {
            *static_cast<bool *>(user) = true;
        };

    uint64_t captured = 0, displayed = 0;
    uint64_t last_captured = 0, last_displayed = 0;
    auto last_report = std::chrono::steady_clock::now();
    uint32_t last_fc = diff->frame_count();

    // Cycle mode: DIFF_EN flips at these deadlines. Deadlines advance from the
    // previous one so the period does not drift.
    using clock = std::chrono::steady_clock;
    const auto phase_len = [&](bool on) {
        return std::chrono::duration_cast<clock::duration>(
            std::chrono::duration<double>(on ? diff_secs : normal_secs));
    };
    auto phase_end = clock::now() + phase_len(diff_on);

    while (!g_quit) {
        int poll_ms = 500;
        if (cycle) {
            const auto now = clock::now();
            if (now >= phase_end) {
                diff_on = !diff_on;
                diff->set_diff(diff_on); // takes effect at the next SOF
                phase_end += phase_len(diff_on);
                if (phase_end <= now) // stalled for a whole phase: resync
                    phase_end = now + phase_len(diff_on);
            }
            // Wake for the next toggle even if no frame / flip arrives.
            const auto left = std::chrono::ceil<std::chrono::milliseconds>(
                phase_end - clock::now());
            if (left.count() < poll_ms)
                poll_ms = left.count() > 0 ? static_cast<int>(left.count()) : 0;
        }

        // Enter pressed on stdin: save the current on-screen luma frame. Done
        // here (not on the stdin thread) because this thread owns fb_screen and
        // will not re-queue it to V4L2 until the next flip, so the DMA cannot
        // overwrite it mid-write. GREY is 8-bit, so the buffer is the raw image.
        if (g_save_req.exchange(false)) {
            if (fb_screen >= 0) {
                dmabuf_sync_read(slot[fb_screen].dmabuf_fd, true);
                std::string path =
                    save_screen_raw(slot[fb_screen].map, gw, gh, luma_stride);
                dmabuf_sync_read(slot[fb_screen].dmabuf_fd, false);
                if (!path.empty())
                    std::cout << "saved current frame -> " << path << "  (view: "
                                 "convert -size " << gw << "x" << gh
                              << " -depth 8 gray:" << path << " out.png)\n";
            } else {
                std::cerr << "no frame on screen yet; nothing to save\n";
            }
        }

        pollfd pfds[2] = {{vfd, POLLIN, 0}, {d.fd, POLLIN, 0}};
        int pr = poll(pfds, 2, poll_ms);
        if (pr == -1) {
            if (errno == EINTR)
                continue;
            fail("poll");
        }
        if (pr == 0)
            continue;

        // DRM page-flip completion.
        if (pfds[1].revents & POLLIN) {
            flip_done = false;
            drmHandleEvent(d.fd, &evctx); // sets flip_done via user_data
            if (flip_done && fb_pending != -1) {
                if (fb_screen != -1)
                    v4l2_qbuf(capture, slot, fb_screen); // previous frame now off-screen
                fb_screen = fb_pending;
                fb_pending = -1;
                ++displayed;
                try_schedule();
            }
        }

        // New captured frame.
        if (pfds[0].revents & POLLIN) {
            v4l2_buffer buf{};
            v4l2_plane planes[VIDEO_MAX_PLANES]{};
            buf.type = buf_type;
            buf.memory = V4L2_MEMORY_DMABUF;
            if (mplane) {
                buf.length = n_planes;
                buf.m.planes = planes;
            }
            if (xioctl(vfd, VIDIOC_DQBUF, &buf) == -1) {
                if (errno == EINTR)
                    continue;
                fail("VIDIOC_DQBUF");
            }
            const size_t used = mplane ? planes[0].bytesused : buf.bytesused;
            if (used == 0) {
                v4l2_qbuf(capture, slot, buf.index);
            } else {
                ++captured;
                if (ae && isp) {
                    // HW statistics: the pixel data is not touched.
                    ae->update(nullptr, gw, gh, luma_stride);
                } else if (ae) {
                    // Read the DMA-written luma coherently (a cached, unsynced
                    // read reports mean ~0 and pins AE). gw x gh top-left region.
                    dmabuf_sync_read(slot[buf.index].dmabuf_fd, true);
                    ae->update(slot[buf.index].map, gw, gh, luma_stride);
                    dmabuf_sync_read(slot[buf.index].dmabuf_fd, false);
                }
                // Keep only the newest ready buffer; drop the previous one.
                if (fb_ready != -1)
                    v4l2_qbuf(capture, slot, fb_ready);
                fb_ready = static_cast<int>(buf.index);
                try_schedule();
            }
        }

        if (!quiet_stats) {
            const auto now = std::chrono::steady_clock::now();
            const double elapsed =
                std::chrono::duration<double>(now - last_report).count();
            if (elapsed >= 2.0) {
                const uint32_t fc = diff->frame_count();
                const double fc_rate = (fc - last_fc) / elapsed;
                last_fc = fc;
                const uint64_t dc = captured - last_captured;
                const uint64_t dd = displayed - last_displayed;
                const uint64_t dropped = dc > dd ? dc - dd : 0;
                // Fixed-width fields so successive lines stay column-aligned.
                // "incoming" = camera capture rate (frames dequeued from V4L2);
                // "displayed" = frames actually page-flipped to the screen.
                const std::ios::fmtflags oldf(std::cout.flags());
                const std::streamsize oldp = std::cout.precision();
                std::cout << std::fixed << std::setprecision(1)
                          << (diff_on ? "diff   | " : "normal | ")
                          << "incoming "  << std::setw(6) << (dc / elapsed) << " fps | "
                          << "displayed " << std::setw(6) << (dd / elapsed) << " fps | "
                          << "dropped "   << std::setw(4) << dropped
                          << " of "       << std::setw(4) << dc
                          << " | window " << std::setprecision(2) << std::setw(5)
                          << elapsed << " s"
                          << " | fc " << std::setw(8) << fc << " ("
                          << std::setprecision(1) << std::setw(6) << fc_rate
                          << "/s)" << std::setprecision(2);
                // Luma diagnostic on the on-screen buffer (we own it, so it is
                // not being overwritten): subsampled min/mean/max. This tells
                // "dark" (low values) from "inverted" (a normal-looking mean but
                // reversed) without a host round-trip.
                if (fb_screen >= 0) {
                    const uint8_t *base = slot[fb_screen].map;
                    dmabuf_sync_read(slot[fb_screen].dmabuf_fd, true);
                    unsigned lo = 255, hi = 0;
                    uint64_t sum = 0, cnt = 0;
                    for (unsigned y = 0; y < gh; y += 8) {
                        const uint8_t *r = base + size_t(y) * luma_stride;
                        for (unsigned x = 0; x < gw; x += 8) {
                            uint8_t v = r[x];
                            lo = v < lo ? v : lo;
                            hi = v > hi ? v : hi;
                            sum += v;
                            ++cnt;
                        }
                    }
                    dmabuf_sync_read(slot[fb_screen].dmabuf_fd, false);
                    std::cout << " | luma[min/mean/max]=" << std::setw(3) << lo << "/"
                              << std::setw(3) << (cnt ? sum / cnt : 0) << "/"
                              << std::setw(3) << hi;
                }
                // Raw-frame (pre-diff) mean from the ISP, plus the sensor's
                // current exposure / gain.
                if (isp) {
                    if (isp->is_hist_data_valid()) {
                        raw_mean = isp->compute_avg_brightness();
                        if (!ae)
                            isp->start_histogram();
                    } else if (!ae) {
                        isp->start_histogram();
                    }
                    std::cout << " | raw mean=";
                    if (raw_mean < 0)
                        std::cout << "  -";
                    else
                        std::cout << std::setprecision(1) << std::setw(5)
                                  << raw_mean;
                }
                if (sensor_fd >= 0)
                    std::cout << " exp=" << std::setw(4)
                              << get_int_ctrl(sensor_fd, V4L2_CID_EXPOSURE,
                                              "exposure")
                              << " gain=" << std::setw(3)
                              << get_int_ctrl(sensor_fd, V4L2_CID_ANALOGUE_GAIN,
                                              "analog gain");
                std::cout << "\n";
                if (isp && !warned_isp_ovfl && isp->is_hist_fifo_err()) {
                    warned_isp_ovfl = true;
                    std::cerr << "warning: ISP HIST_FIFO_ERR set -- histogram "
                                 "bins may undercount (video and raw mean are "
                                 "unaffected)\n";
                }
                // Sticky error bits: report whenever non-zero, then clear.
                if (uint32_t e = diff->errors()) {
                    std::cerr << "img_diff ERROR 0x" << std::hex << e << std::dec
                              << ": " << ImgDiff::format_errors(e) << "\n";
                    diff->clear_errors();
                }
                std::cout.flags(oldf);
                std::cout.precision(oldp);
                last_captured = captured;
                last_displayed = displayed;
                last_report = now;
            }
        }
    }

    // --- cleanup ------------------------------------------------------------

    // Stop the stdin frame-grab thread (it polls with a 200 ms timeout, so it
    // observes g_quit and returns promptly).
    if (stdin_mon.joinable())
        stdin_mon.join();

    if (xioctl(vfd, VIDIOC_STREAMOFF, &type_int) == -1)
        std::cerr << "warning: VIDIOC_STREAMOFF: " << strerror(errno) << "\n";

    // Stop passing video (drops frames at the IP; settings preserved).
    diff->enable_stream(false);
    g_diff = nullptr;

    // Turn our overlay plane off so it stops covering the console.
    if (d.plane_id)
        drmModeSetPlane(d.fd, d.plane_id, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    if (d.mode_blob_id)
        drmModeDestroyPropertyBlob(d.fd, d.mode_blob_id);

    // Restore the previous CRTC config so the console (fbcon) comes back.
    if (d.saved_crtc) {
        drmModeSetCrtc(d.fd, d.saved_crtc->crtc_id, d.saved_crtc->buffer_id,
                       d.saved_crtc->x, d.saved_crtc->y, &d.conn_id, 1,
                       &d.saved_crtc->mode);
        drmModeFreeCrtc(d.saved_crtc);
    }
    for (unsigned i = 0; i < nbuf; ++i) {
        if (slot[i].fb_id)
            drmModeRmFB(d.fd, slot[i].fb_id);
        if (slot[i].dmabuf_fd >= 0)
            close(slot[i].dmabuf_fd);
        if (slot[i].map)
            munmap(slot[i].map, slot[i].size);
        if (slot[i].handle) {
            drm_mode_destroy_dumb dreq{};
            dreq.handle = slot[i].handle;
            drmIoctl(d.fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        }
    }
    if (d.chroma_map)
        munmap(d.chroma_map, d.chroma_size);
    if (d.chroma_handle) {
        drm_mode_destroy_dumb dreq{};
        dreq.handle = d.chroma_handle;
        drmIoctl(d.fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
    }
    if (d.master)
        drmDropMaster(d.fd);
    close(d.fd);

    ae.reset();
    isp.reset();
    if (sensor_fd >= 0)
        close(sensor_fd);
    diff.reset();
    close(vfd);
    std::cout << "Stopped.\n";
    return 0;
}
