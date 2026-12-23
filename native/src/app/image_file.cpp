#include "app/image_file.hpp"

#include <objbase.h>
#include <wincodec.h>
#include <wrl/client.h>

namespace app {
std::optional<Image> load_image(const std::filesystem::path& file) {
    using Microsoft::WRL::ComPtr;
    // Balanced below when it succeeded; RPC_E_CHANGED_MODE: COM is already up on this thread, the other way.
    const HRESULT com = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    struct Leave {
        bool on;
        ~Leave() { if (on) CoUninitialize(); }
    } leave{SUCCEEDED(com)};
    ComPtr<IWICImagingFactory> f;
    if (FAILED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&f)))) return {};
    ComPtr<IWICBitmapDecoder> dec;
    if (FAILED(f->CreateDecoderFromFilename(file.c_str(), nullptr, GENERIC_READ, WICDecodeMetadataCacheOnDemand, &dec))) return {};
    ComPtr<IWICBitmapFrameDecode> frame;
    if (FAILED(dec->GetFrame(0, &frame))) return {};
    ComPtr<IWICFormatConverter> conv;
    if (FAILED(f->CreateFormatConverter(&conv))) return {};
    if (FAILED(conv->Initialize(frame.Get(), GUID_WICPixelFormat32bppRGBA, WICBitmapDitherTypeNone, nullptr, 0, WICBitmapPaletteTypeCustom)))
        return {};
    Image im;
    if (FAILED(conv->GetSize(&im.w, &im.h)) || !im.w || !im.h || im.w > 8192 || im.h > 8192) return {};
    im.rgba.resize(size_t(im.w) * im.h * 4);
    if (FAILED(conv->CopyPixels(nullptr, im.w * 4, UINT(im.rgba.size()), im.rgba.data()))) return {};
    return im;
}
}  // namespace app
