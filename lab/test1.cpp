#include <sys/utsname.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>

static std::optional<std::string> read_first_matching_value_from_cpuinfo() {
  std::ifstream in("/proc/cpuinfo");
  if (!in) return std::nullopt;

  std::string line;
  while (std::getline(in, line)) {
    auto pos = line.find(':');
    if (pos == std::string::npos) continue;
    std::string key = line.substr(0, pos);
    std::string value = line.substr(pos + 1);

    auto ltrim = [](std::string& s) {
      size_t i = 0;
      while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
      s.erase(0, i);
    };
    auto rtrim = [](std::string& s) {
      size_t i = s.size();
      while (i > 0 && std::isspace(static_cast<unsigned char>(s[i - 1]))) --i;
      s.erase(i);
    };
    ltrim(key);
    rtrim(key);
    ltrim(value);
    rtrim(value);

    if (key == "model name" || key == "Hardware" || key == "Processor") {
      if (!value.empty()) return value;
    }
  }
  return std::nullopt;
}

static std::optional<std::string> read_kernel_release() {
  struct utsname buf {};
  if (uname(&buf) != 0) return std::nullopt;
  return std::string(buf.release);
}

static std::optional<double> read_uptime_seconds() {
  std::ifstream in("/proc/uptime");
  if (!in) return std::nullopt;
  double uptime = 0.0;
  in >> uptime;
  if (!in) return std::nullopt;
  return uptime;
}

struct CpuTimesSeconds {
  double user = 0.0;
  double kernel = 0.0;
  double idle = 0.0;
};

static std::optional<CpuTimesSeconds> read_cpu_times_seconds() {
  std::ifstream in("/proc/stat");
  if (!in) return std::nullopt;

  std::string tag;
  in >> tag;
  if (!in || tag != "cpu") return std::nullopt;

  // Linux /proc/stat "cpu" line fields (in jiffies):
  // user nice system idle iowait irq softirq steal guest guest_nice
  uint64_t user = 0, nice = 0, system = 0, idle = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
  in >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal;
  if (!in) return std::nullopt;

  const long hz = sysconf(_SC_CLK_TCK);
  if (hz <= 0) return std::nullopt;

  CpuTimesSeconds out;
  out.user = static_cast<double>(user + nice) / static_cast<double>(hz);
  out.kernel = static_cast<double>(system + irq + softirq) / static_cast<double>(hz);
  out.idle = static_cast<double>(idle + iowait) / static_cast<double>(hz);
  return out;
}

struct MemInfoKiB {
  uint64_t total_kib = 0;
  uint64_t available_kib = 0;
};

static std::optional<MemInfoKiB> read_meminfo_kib() {
  std::ifstream in("/proc/meminfo");
  if (!in) return std::nullopt;

  MemInfoKiB out;
  std::string key;
  while (in >> key) {
    if (key == "MemTotal:") {
      in >> out.total_kib;
    } else if (key == "MemAvailable:") {
      in >> out.available_kib;
    }
    // skip rest of line (value units etc)
    in.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    if (out.total_kib && out.available_kib) break;
  }

  if (!out.total_kib || !out.available_kib) return std::nullopt;
  return out;
}

static std::optional<uint64_t> read_processes_created_since_boot() {
  std::ifstream in("/proc/stat");
  if (!in) return std::nullopt;

  std::string line;
  while (std::getline(in, line)) {
    std::istringstream iss(line);
    std::string key;
    iss >> key;
    if (key == "processes") {
      uint64_t v = 0;
      iss >> v;
      if (iss) return v;
      return std::nullopt;
    }
  }
  return std::nullopt;
}

static std::string format_uptime(double seconds) {
  if (!std::isfinite(seconds) || seconds < 0) return "N/A";
  uint64_t total = static_cast<uint64_t>(std::llround(seconds));
  uint64_t days = total / 86400;
  total %= 86400;
  uint64_t hours = total / 3600;
  total %= 3600;
  uint64_t minutes = total / 60;
  uint64_t secs = total % 60;

  std::ostringstream out;
  if (days) out << days << "d ";
  out << std::setw(2) << std::setfill('0') << hours << ":";
  out << std::setw(2) << std::setfill('0') << minutes << ":";
  out << std::setw(2) << std::setfill('0') << secs;
  return out.str();
}

int main() {
  auto cpu_model = read_first_matching_value_from_cpuinfo().value_or("N/A");
  auto kernel = read_kernel_release().value_or("N/A");
  auto uptime = read_uptime_seconds();
  auto cpu_times = read_cpu_times_seconds();
  auto mem = read_meminfo_kib();
  auto processes = read_processes_created_since_boot();

  std::cout << "1. CPU类型及型号: " << cpu_model << "\n";
  std::cout << "2. Linux内核版本号: " << kernel << "\n";
  std::cout << "3. 系统最近一次启动以来经历的时间: " << (uptime ? format_uptime(*uptime) : "N/A") << "\n";

  if (cpu_times) {
    std::cout << "4. CPU时间花费(用户态/内核态/空闲态, 秒): " << std::fixed << std::setprecision(2)
              << cpu_times->user << " / " << cpu_times->kernel << " / " << cpu_times->idle << "\n";
  } else {
    std::cout << "4. CPU时间花费(用户态/内核态/空闲态): N/A\n";
  }

  if (mem) {
    const uint64_t used_kib = (mem->total_kib > mem->available_kib) ? (mem->total_kib - mem->available_kib) : 0;
    auto to_mib = [](uint64_t kib) { return static_cast<double>(kib) / 1024.0; };
    std::cout << "5. 内存使用情况(已使用/可用, MiB): " << std::fixed << std::setprecision(1) << to_mib(used_kib)
              << " / " << to_mib(mem->available_kib) << "\n";
  } else {
    std::cout << "5. 内存使用情况(已使用/可用): N/A\n";
  }

  std::cout << "6. 系统启动以来创建的进程数: " << (processes ? std::to_string(*processes) : "N/A") << "\n";
  return 0;
}
