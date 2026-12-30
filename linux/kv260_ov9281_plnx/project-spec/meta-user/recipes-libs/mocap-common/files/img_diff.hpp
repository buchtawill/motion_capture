// mocap/img_diff.hpp: UIO-based Linux driver for the img_diff IP (sequential
// frame subtraction: out = max(frame N - frame N-1, 0) per 8-bit pixel; the
// first frame after enabling diff is all zeros). AXI4-Lite only, no interrupt.
//
// The IP sits inline between the CSI-2 RX and the VDMA: STREAM_EN=0 drops ALL
// video, so nothing reaches the VDMA until enable_stream(true). Width must be
// a multiple of 4 and 20 <= width*height <= max_pixels().
//
// RAII (munmap + close in the destructor). Non-copyable, movable.

#pragma once

#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>

#include <mocap/img_diff_regs.h>
#include <mocap/uio.hpp>

namespace mocap {

class ImgDiff {
public:
    // --- Factory methods ----------------------------------------------------

    static std::unique_ptr<ImgDiff> open(const std::string &uio_path) {
        Uio uio;
        if (!uio.open(uio_path, kMapSize, "ImgDiff"))
            return nullptr;
        std::cout << "ImgDiff: opened " << uio_path << "\n";
        return std::unique_ptr<ImgDiff>(new ImgDiff(std::move(uio)));
    }

    // Find the UIO device whose name contains name_substr (the DT node name).
    static std::unique_ptr<ImgDiff> discover(
        const std::string &name_substr = "img_diff") {
        std::string path = Uio::find(name_substr);
        if (path.empty()) {
            std::cerr << "ImgDiff: no UIO device matching '" << name_substr
                      << "'\n";
            return nullptr;
        }
        return open(path);
    }

    ImgDiff(const ImgDiff &) = delete;
    ImgDiff &operator=(const ImgDiff &) = delete;
    ImgDiff(ImgDiff &&) noexcept = default;
    ImgDiff &operator=(ImgDiff &&) noexcept = default;

    volatile img_diff_regs_t *regs() const { return regs_; }
    int uio_fd() const { return uio_.fd(); }
    const std::string &uio_dev_path() const { return uio_.path(); }

    // --- Control ------------------------------------------------------------

    // Pass video through to the VDMA (false = drop everything).
    void enable_stream(bool en) { set_ctrl_bit(IMG_DIFF_REGS__CTRL_REG__STREAM_EN_bm, en); }
    // true = frame subtraction, false = plain passthrough.
    void set_diff(bool en) { set_ctrl_bit(IMG_DIFF_REGS__CTRL_REG__DIFF_EN_bm, en); }

    bool stream_enabled() const {
        return (regs_->CTRL & IMG_DIFF_REGS__CTRL_REG__STREAM_EN_bm) != 0;
    }
    bool diff_enabled() const {
        return (regs_->CTRL & IMG_DIFF_REGS__CTRL_REG__DIFF_EN_bm) != 0;
    }

    void set_size(uint16_t w, uint16_t h) {
        regs_->IMG_WIDTH = w & IMG_DIFF_REGS__IMG_WIDTH_REG__IMG_WIDTH_bm;
        regs_->IMG_HEIGHT = h & IMG_DIFF_REGS__IMG_HEIGHT_REG__IMG_HEIGHT_bm;
    }
    void get_size(uint16_t &w, uint16_t &h) const {
        w = static_cast<uint16_t>(regs_->IMG_WIDTH & IMG_DIFF_REGS__IMG_WIDTH_REG__IMG_WIDTH_bm);
        h = static_cast<uint16_t>(regs_->IMG_HEIGHT & IMG_DIFF_REGS__IMG_HEIGHT_REG__IMG_HEIGHT_bm);
    }

    // --- Status -------------------------------------------------------------

    // Raw sticky error bits (IMG_DIFF_REGS__ERROR_REG__*_bm).
    uint32_t errors() const { return regs_->ERROR; }
    // Write-1-to-clear (all bits).
    void clear_errors() { regs_->ERROR = ERROR_MASK; }

    // "DIM_ERR|SOF_MISSING"-style text for the set bits; "none" if zero.
    static std::string format_errors(uint32_t e) {
        struct Bit { uint32_t bm; const char *name; };
        static const Bit bits[] = {
            {IMG_DIFF_REGS__ERROR_REG__DIM_ERR_bm, "DIM_ERR"},
            {IMG_DIFF_REGS__ERROR_REG__EOL_EARLY_bm, "EOL_EARLY"},
            {IMG_DIFF_REGS__ERROR_REG__EOL_MISSING_bm, "EOL_MISSING"},
            {IMG_DIFF_REGS__ERROR_REG__SOF_EARLY_bm, "SOF_EARLY"},
            {IMG_DIFF_REGS__ERROR_REG__SOF_MISSING_bm, "SOF_MISSING"},
        };
        std::string s;
        for (const Bit &b : bits) {
            if (e & b.bm) {
                if (!s.empty())
                    s += '|';
                s += b.name;
                e &= ~b.bm;
            }
        }
        if (e) {
            if (!s.empty())
                s += '|';
            s += "UNKNOWN(0x" + hex(e) + ")";
        }
        return s.empty() ? "none" : s;
    }

    uint32_t frame_count() const { return regs_->FRAME_COUNT; }
    uint32_t max_pixels() const { return regs_->MAX_PIXELS; }

private:
    static constexpr size_t kMapSize = 0x1000;
    static constexpr uint32_t ERROR_MASK =
        IMG_DIFF_REGS__ERROR_REG__DIM_ERR_bm |
        IMG_DIFF_REGS__ERROR_REG__EOL_EARLY_bm |
        IMG_DIFF_REGS__ERROR_REG__EOL_MISSING_bm |
        IMG_DIFF_REGS__ERROR_REG__SOF_EARLY_bm |
        IMG_DIFF_REGS__ERROR_REG__SOF_MISSING_bm;

    Uio uio_;
    volatile img_diff_regs_t *regs_ = nullptr;

    explicit ImgDiff(Uio &&uio)
        : uio_(std::move(uio)),
          regs_(static_cast<volatile img_diff_regs_t *>(uio_.map())) {}

    void set_ctrl_bit(uint32_t bm, bool on) {
        uint32_t c = regs_->CTRL;
        regs_->CTRL = on ? (c | bm) : (c & ~bm);
    }

    static std::string hex(uint32_t v) {
        char b[16];
        snprintf(b, sizeof b, "%x", v);
        return b;
    }
};

}  // namespace mocap
