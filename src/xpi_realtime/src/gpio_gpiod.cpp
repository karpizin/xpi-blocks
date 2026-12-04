// libgpiod backend. libgpiod 1.x (Ubuntu 22.04 / ROS 2 Humble, Raspberry Pi OS bookworm)
// and 2.x (Ubuntu 24.04, Pi OS trixie) have different APIs; CMake defines XPI_GPIOD_V2
// for the latter.
#include <gpiod.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <dirent.h>
#include <stdexcept>
#include <string>
#include <vector>

#include "xpi_realtime/gpio.hpp"

namespace xpi_realtime
{

namespace
{
// Labels of the GPIO controller wired to the 40-pin header (Pi 1-4: bcm2835/2711, Pi 5: rp1).
bool is_header_chip(const std::string & label)
{
  return label == "pinctrl-bcm2711" || label == "pinctrl-bcm2835" || label == "pinctrl-rp1" ||
         label == "pinctrl-bcm2712";
}

std::string errno_text() {return std::strerror(errno);}

std::vector<std::string> chip_paths()
{
  std::vector<std::string> out;
  if (DIR * d = opendir("/dev")) {
    while (dirent * e = readdir(d)) {
      if (std::strncmp(e->d_name, "gpiochip", 8) == 0) {
        out.push_back(std::string("/dev/") + e->d_name);
      }
    }
    closedir(d);
  }
  std::sort(out.begin(), out.end());
  return out;
}

std::string normalize(const std::string & name)
{
  if (name.empty() || name[0] == '/') {
    return name;
  }
  if (std::all_of(name.begin(), name.end(), ::isdigit)) {
    return "/dev/gpiochip" + name;
  }
  return "/dev/" + name;
}
}  // namespace

#ifndef XPI_GPIOD_V2  // ------------------------------------------------------------ v1

namespace
{
int bias_flags(Bias b)
{
  switch (b) {
    case Bias::kPullUp: return GPIOD_LINE_REQUEST_FLAG_BIAS_PULL_UP;
    case Bias::kPullDown: return GPIOD_LINE_REQUEST_FLAG_BIAS_PULL_DOWN;
    case Bias::kDisabled: return GPIOD_LINE_REQUEST_FLAG_BIAS_DISABLE;
    default: return 0;
  }
}

class V1Output : public OutputLine
{
public:
  explicit V1Output(gpiod_line * line) : line_(line) {}
  ~V1Output() override {gpiod_line_release(line_);}
  void set(bool high) override {gpiod_line_set_value(line_, high ? 1 : 0);}

private:
  gpiod_line * line_;
};

class V1Input : public InputLine
{
public:
  explicit V1Input(gpiod_line * line) : line_(line) {}
  ~V1Input() override {gpiod_line_release(line_);}
  bool get() override
  {
    const int v = gpiod_line_get_value(line_);
    if (v < 0) {
      throw std::runtime_error("reading GPIO: " + errno_text());
    }
    return v != 0;
  }

private:
  gpiod_line * line_;
};

class V1Edges : public EdgeInput
{
public:
  V1Edges(gpiod_line_bulk bulk, std::vector<unsigned> offsets)
  : bulk_(bulk), offsets_(std::move(offsets)) {}
  ~V1Edges() override {gpiod_line_release_bulk(&bulk_);}

  std::vector<bool> levels() override
  {
    std::vector<int> v(offsets_.size());
    if (gpiod_line_get_value_bulk(&bulk_, v.data()) < 0) {
      throw std::runtime_error("reading GPIO levels: " + errno_text());
    }
    return std::vector<bool>(v.begin(), v.end());
  }

  bool wait(std::chrono::nanoseconds timeout, std::vector<EdgeEvent> & out) override
  {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(timeout.count() / 1000000000LL);
    ts.tv_nsec = static_cast<long>(timeout.count() % 1000000000LL);
    gpiod_line_bulk ready;
    gpiod_line_bulk_init(&ready);
    const int rc = gpiod_line_event_wait_bulk(&bulk_, &ts, &ready);
    if (rc < 0) {
      throw std::runtime_error("waiting for GPIO edges: " + errno_text());
    }
    if (rc == 0) {
      return false;
    }
    const size_t first = out.size();
    gpiod_line_event buf[64];
    for (unsigned i = 0; i < gpiod_line_bulk_num_lines(&ready); ++i) {
      gpiod_line * line = gpiod_line_bulk_get_line(&ready, i);
      const int n = gpiod_line_event_read_multiple(line, buf, 64);
      for (int k = 0; k < n; ++k) {
        out.push_back({gpiod_line_offset(line), buf[k].event_type == GPIOD_LINE_EVENT_RISING_EDGE,
            static_cast<int64_t>(buf[k].ts.tv_sec) * 1000000000LL + buf[k].ts.tv_nsec});
      }
    }
    // v1 queues events per line; restore the order across lines from the timestamps.
    std::stable_sort(out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
      [](const EdgeEvent & a, const EdgeEvent & b) {return a.timestamp_ns < b.timestamp_ns;});
    return true;
  }

private:
  gpiod_line_bulk bulk_;
  std::vector<unsigned> offsets_;
};

class V1Chip : public GpioChip
{
public:
  V1Chip(gpiod_chip * chip, std::string consumer) : chip_(chip), consumer_(std::move(consumer)) {}
  ~V1Chip() override {gpiod_chip_close(chip_);}

  std::unique_ptr<OutputLine> output(unsigned offset, bool initial) override
  {
    gpiod_line * line = gpiod_chip_get_line(chip_, offset);
    if (!line || gpiod_line_request_output(line, consumer_.c_str(), initial ? 1 : 0) < 0) {
      throw std::runtime_error("GPIO " + std::to_string(offset) + " as output: " + errno_text());
    }
    return std::make_unique<V1Output>(line);
  }

  std::unique_ptr<InputLine> input(unsigned offset, Bias bias) override
  {
    gpiod_line * line = gpiod_chip_get_line(chip_, offset);
    if (!line || gpiod_line_request_input_flags(line, consumer_.c_str(), bias_flags(bias)) < 0) {
      throw std::runtime_error("GPIO " + std::to_string(offset) + " as input: " + errno_text());
    }
    return std::make_unique<V1Input>(line);
  }

  std::unique_ptr<EdgeInput> edges(
    const std::vector<unsigned> & offsets, Bias bias, Edge edge) override
  {
    gpiod_line_bulk bulk;
    gpiod_line_bulk_init(&bulk);
    for (unsigned o : offsets) {
      gpiod_line * line = gpiod_chip_get_line(chip_, o);
      if (!line) {
        throw std::runtime_error("GPIO " + std::to_string(o) + ": " + errno_text());
      }
      gpiod_line_bulk_add(&bulk, line);
    }
    gpiod_line_request_config cfg{};
    cfg.consumer = consumer_.c_str();
    cfg.request_type = edge == Edge::kRising ? GPIOD_LINE_REQUEST_EVENT_RISING_EDGE :
      edge == Edge::kFalling ? GPIOD_LINE_REQUEST_EVENT_FALLING_EDGE :
      GPIOD_LINE_REQUEST_EVENT_BOTH_EDGES;
    cfg.flags = bias_flags(bias);
    if (gpiod_line_request_bulk(&bulk, &cfg, nullptr) < 0) {
      throw std::runtime_error("GPIO edge events: " + errno_text());
    }
    return std::make_unique<V1Edges>(bulk, offsets);
  }

  std::string name() const override {return gpiod_chip_name(chip_);}

private:
  gpiod_chip * chip_;
  std::string consumer_;
};

std::string chip_label(const std::string & path)
{
  gpiod_chip * c = gpiod_chip_open(path.c_str());
  if (!c) {
    return {};
  }
  std::string label = gpiod_chip_label(c);
  gpiod_chip_close(c);
  return label;
}

gpiod_chip * open_path(const std::string & path) {return gpiod_chip_open(path.c_str());}
}  // namespace

#else  // ----------------------------------------------------------------------------- v2

namespace
{
gpiod_line_bias v2_bias(Bias b)
{
  switch (b) {
    case Bias::kPullUp: return GPIOD_LINE_BIAS_PULL_UP;
    case Bias::kPullDown: return GPIOD_LINE_BIAS_PULL_DOWN;
    case Bias::kDisabled: return GPIOD_LINE_BIAS_DISABLED;
    default: return GPIOD_LINE_BIAS_AS_IS;
  }
}

gpiod_line_request * request(gpiod_chip * chip, const std::string & consumer,
  const std::vector<unsigned> & offsets, gpiod_line_settings * settings)
{
  gpiod_line_config * lc = gpiod_line_config_new();
  gpiod_request_config * rc = gpiod_request_config_new();
  gpiod_line_request * req = nullptr;
  if (lc && rc &&
    gpiod_line_config_add_line_settings(lc, offsets.data(), offsets.size(), settings) == 0)
  {
    gpiod_request_config_set_consumer(rc, consumer.c_str());
    req = gpiod_chip_request_lines(chip, rc, lc);
  }
  const std::string err = errno_text();
  gpiod_request_config_free(rc);
  gpiod_line_config_free(lc);
  gpiod_line_settings_free(settings);
  if (!req) {
    throw std::runtime_error("GPIO request: " + err);
  }
  return req;
}

class V2Output : public OutputLine
{
public:
  V2Output(gpiod_line_request * req, unsigned offset) : req_(req), offset_(offset) {}
  ~V2Output() override {gpiod_line_request_release(req_);}
  void set(bool high) override
  {
    gpiod_line_request_set_value(req_, offset_,
      high ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
  }

private:
  gpiod_line_request * req_;
  unsigned offset_;
};

class V2Input : public InputLine
{
public:
  V2Input(gpiod_line_request * req, unsigned offset) : req_(req), offset_(offset) {}
  ~V2Input() override {gpiod_line_request_release(req_);}
  bool get() override
  {
    const gpiod_line_value v = gpiod_line_request_get_value(req_, offset_);
    if (v == GPIOD_LINE_VALUE_ERROR) {
      throw std::runtime_error("reading GPIO: " + errno_text());
    }
    return v == GPIOD_LINE_VALUE_ACTIVE;
  }

private:
  gpiod_line_request * req_;
  unsigned offset_;
};

class V2Edges : public EdgeInput
{
public:
  V2Edges(gpiod_line_request * req, std::vector<unsigned> offsets)
  : req_(req), offsets_(std::move(offsets)), buf_(gpiod_edge_event_buffer_new(64)) {}
  ~V2Edges() override
  {
    gpiod_edge_event_buffer_free(buf_);
    gpiod_line_request_release(req_);
  }

  std::vector<bool> levels() override
  {
    std::vector<gpiod_line_value> v(offsets_.size());
    if (gpiod_line_request_get_values(req_, v.data()) < 0) {
      throw std::runtime_error("reading GPIO levels: " + errno_text());
    }
    std::vector<bool> out;
    for (auto x : v) {
      out.push_back(x == GPIOD_LINE_VALUE_ACTIVE);
    }
    return out;
  }

  bool wait(std::chrono::nanoseconds timeout, std::vector<EdgeEvent> & out) override
  {
    const int rc = gpiod_line_request_wait_edge_events(req_, timeout.count());
    if (rc < 0) {
      throw std::runtime_error("waiting for GPIO edges: " + errno_text());
    }
    if (rc == 0) {
      return false;
    }
    const int n = gpiod_line_request_read_edge_events(req_, buf_, 64);
    for (int i = 0; i < n; ++i) {
      gpiod_edge_event * ev = gpiod_edge_event_buffer_get_event(buf_, static_cast<unsigned long>(i));
      out.push_back({gpiod_edge_event_get_line_offset(ev),
          gpiod_edge_event_get_event_type(ev) == GPIOD_EDGE_EVENT_RISING_EDGE,
          static_cast<int64_t>(gpiod_edge_event_get_timestamp_ns(ev))});
    }
    return true;
  }

private:
  gpiod_line_request * req_;
  std::vector<unsigned> offsets_;
  gpiod_edge_event_buffer * buf_;
};

class V2Chip : public GpioChip
{
public:
  V2Chip(gpiod_chip * chip, std::string consumer, std::string path)
  : chip_(chip), consumer_(std::move(consumer)), path_(std::move(path)) {}
  ~V2Chip() override {gpiod_chip_close(chip_);}

  std::unique_ptr<OutputLine> output(unsigned offset, bool initial) override
  {
    gpiod_line_settings * s = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(s, initial ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
    return std::make_unique<V2Output>(request(chip_, consumer_, {offset}, s), offset);
  }

  std::unique_ptr<InputLine> input(unsigned offset, Bias bias) override
  {
    gpiod_line_settings * s = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_INPUT);
    gpiod_line_settings_set_bias(s, v2_bias(bias));
    return std::make_unique<V2Input>(request(chip_, consumer_, {offset}, s), offset);
  }

  std::unique_ptr<EdgeInput> edges(
    const std::vector<unsigned> & offsets, Bias bias, Edge edge) override
  {
    gpiod_line_settings * s = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_INPUT);
    gpiod_line_settings_set_edge_detection(s, edge == Edge::kRising ? GPIOD_LINE_EDGE_RISING :
      edge == Edge::kFalling ? GPIOD_LINE_EDGE_FALLING : GPIOD_LINE_EDGE_BOTH);
    gpiod_line_settings_set_bias(s, v2_bias(bias));
    gpiod_line_settings_set_event_clock(s, GPIOD_LINE_CLOCK_MONOTONIC);
    return std::make_unique<V2Edges>(request(chip_, consumer_, offsets, s), offsets);
  }

  std::string name() const override {return path_;}

private:
  gpiod_chip * chip_;
  std::string consumer_;
  std::string path_;
};

std::string chip_label(const std::string & path)
{
  gpiod_chip * c = gpiod_chip_open(path.c_str());
  if (!c) {
    return {};
  }
  std::string label;
  if (gpiod_chip_info * info = gpiod_chip_get_info(c)) {
    label = gpiod_chip_info_get_label(info);
    gpiod_chip_info_free(info);
  }
  gpiod_chip_close(c);
  return label;
}

gpiod_chip * open_path(const std::string & path) {return gpiod_chip_open(path.c_str());}
}  // namespace

#endif  // ----------------------------------------------------------------------------

std::unique_ptr<GpioChip> open_gpio_chip(const std::string & name, const std::string & consumer)
{
  std::string path = normalize(name);
  if (path.empty()) {
    const auto paths = chip_paths();
    for (const auto & p : paths) {
      if (is_header_chip(chip_label(p))) {
        path = p;
        break;
      }
    }
    if (path.empty()) {
      path = "/dev/gpiochip0";
    }
  }
  gpiod_chip * chip = open_path(path);
  if (!chip) {
    throw std::runtime_error("cannot open " + path + ": " + errno_text() +
            " (is the device passed to the container and readable by this user?)");
  }
#ifdef XPI_GPIOD_V2
  return std::make_unique<V2Chip>(chip, consumer, path);
#else
  return std::make_unique<V1Chip>(chip, consumer);
#endif
}

}  // namespace xpi_realtime
