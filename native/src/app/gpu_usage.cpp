#include "app/gpu_usage.hpp"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <pdh.h>
#include <pdhmsg.h>

#include <algorithm>
#include <cwchar>
#include <map>
#include <string>
#include <vector>

namespace app {

struct GpuUsage::Impl {
    PDH_HQUERY query = nullptr;
    PDH_HCOUNTER counter = nullptr;
    std::wstring prefix;  // "pid_1234_"
    std::vector<unsigned char> buf;
};

GpuUsage::GpuUsage() : p_(std::make_unique<Impl>()) {
    p_->prefix = L"pid_" + std::to_wstring(GetCurrentProcessId()) + L"_";
    if (PdhOpenQueryW(nullptr, 0, &p_->query) != ERROR_SUCCESS) {
        p_->query = nullptr;
        return;
    }
    // Every process's engines: this one's are picked out by instance name (pid_<id>_..._engtype_<type>).
    if (PdhAddEnglishCounterW(p_->query, L"\\GPU Engine(*)\\Utilization Percentage", 0, &p_->counter) != ERROR_SUCCESS) {
        PdhCloseQuery(p_->query);
        p_->query = nullptr;
        p_->counter = nullptr;
        return;
    }
    PdhCollectQueryData(p_->query);  // the first reading of a rate
}

GpuUsage::~GpuUsage() {
    if (p_ && p_->query) PdhCloseQuery(p_->query);
}

bool GpuUsage::available() const { return p_->query != nullptr; }

std::optional<double> GpuUsage::sample() {
    if (!p_->query) return std::nullopt;
    if (PdhCollectQueryData(p_->query) != ERROR_SUCCESS) return std::nullopt;
    DWORD size = 0, count = 0;
    PDH_STATUS st = PdhGetFormattedCounterArrayW(p_->counter, PDH_FMT_DOUBLE | PDH_FMT_NOCAP100, &size, &count, nullptr);
    if (st != PDH_MORE_DATA || size == 0) return std::nullopt;
    p_->buf.resize(size);
    auto* items = reinterpret_cast<PDH_FMT_COUNTERVALUE_ITEM_W*>(p_->buf.data());
    if (PdhGetFormattedCounterArrayW(p_->counter, PDH_FMT_DOUBLE | PDH_FMT_NOCAP100, &size, &count, items) != ERROR_SUCCESS)
        return std::nullopt;
    std::map<std::wstring, double> by_type;
    bool any = false;
    for (DWORD i = 0; i < count; ++i) {
        const wchar_t* name = items[i].szName;
        if (!name || std::wcsncmp(name, p_->prefix.c_str(), p_->prefix.size()) != 0) continue;
        if (items[i].FmtValue.CStatus != PDH_CSTATUS_VALID_DATA && items[i].FmtValue.CStatus != PDH_CSTATUS_NEW_DATA) continue;
        const wchar_t* t = std::wcsstr(name, L"engtype_");
        by_type[t ? std::wstring(t + 8) : std::wstring()] += items[i].FmtValue.doubleValue;
        any = true;
    }
    if (!any) return std::nullopt;
    double busiest = 0;
    for (auto& [type, v] : by_type) busiest = std::max(busiest, v);
    return std::min(busiest, 100.0);
}

}  // namespace app
