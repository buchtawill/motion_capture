// mocap/uio.hpp: tiny reusable UIO helper (find by name, open, mmap a register
// window, RAII teardown). Shared by MocapPipeline, ImgDiff, ...
//
// Move-only. A default-constructed / moved-from Uio is invalid (fd() == -1).

#pragma once

#include <cerrno>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <string>

#include <dirent.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace mocap {

class Uio {
public:
    Uio() = default;
    ~Uio() { close(); }

    Uio(const Uio &) = delete;
    Uio &operator=(const Uio &) = delete;
    Uio(Uio &&o) noexcept { take(o); }
    Uio &operator=(Uio &&o) noexcept {
        if (this != &o) {
            close();
            take(o);
        }
        return *this;
    }

    // Scan /sys/class/uio/*/name for a name containing name_substr. Returns
    // "/dev/uioN" or an empty string.
    static std::string find(const std::string &name_substr) {
        DIR *d = opendir("/sys/class/uio");
        if (!d)
            return {};
        for (dirent *de = readdir(d); de; de = readdir(d)) {
            if (de->d_name[0] == '.')
                continue;
            std::string npath =
                "/sys/class/uio/" + std::string(de->d_name) + "/name";
            int nfd = ::open(npath.c_str(), O_RDONLY);
            if (nfd == -1)
                continue;
            char buf[256] = {};
            ssize_t n = ::read(nfd, buf, sizeof(buf) - 1);
            ::close(nfd);
            if (n > 0) {
                if (buf[n - 1] == '\n')
                    buf[n - 1] = '\0';
                if (std::string(buf).find(name_substr) != std::string::npos) {
                    closedir(d);
                    return "/dev/" + std::string(de->d_name);
                }
            }
        }
        closedir(d);
        return {};
    }

    // Open uio_path and map map_size bytes of region 0. Errors are printed to
    // stderr prefixed with `tag`. Returns false on failure (object unchanged).
    bool open(const std::string &uio_path, size_t map_size,
              const char *tag = "Uio") {
        close();
        int fd = ::open(uio_path.c_str(), O_RDWR | O_SYNC);
        if (fd == -1) {
            std::cerr << tag << ": cannot open " << uio_path << ": "
                      << strerror(errno) << "\n";
            return false;
        }
        void *map = mmap(nullptr, map_size, PROT_READ | PROT_WRITE,
                         MAP_SHARED, fd, 0);
        if (map == MAP_FAILED) {
            std::cerr << tag << ": mmap failed: " << strerror(errno) << "\n";
            ::close(fd);
            return false;
        }
        fd_ = fd;
        map_ = map;
        map_size_ = map_size;
        path_ = uio_path;
        return true;
    }

    void close() {
        if (map_)
            munmap(map_, map_size_);
        if (fd_ != -1)
            ::close(fd_);
        fd_ = -1;
        map_ = nullptr;
        map_size_ = 0;
    }

    bool valid() const { return fd_ != -1 && map_ != nullptr; }
    int fd() const { return fd_; }
    void *map() const { return map_; }
    size_t map_size() const { return map_size_; }
    const std::string &path() const { return path_; }

private:
    void take(Uio &o) {
        fd_ = o.fd_;
        map_ = o.map_;
        map_size_ = o.map_size_;
        path_ = std::move(o.path_);
        o.fd_ = -1;
        o.map_ = nullptr;
        o.map_size_ = 0;
    }

    int fd_ = -1;
    void *map_ = nullptr;
    size_t map_size_ = 0;
    std::string path_;
};

}  // namespace mocap
