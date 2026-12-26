#include "export/ViewportVideoExporter.h"

#include <QDir>
#include <QSize>

#include <algorithm>
#include <cstring>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <wrl/client.h>
#endif

namespace gt::exporting {

#ifdef _WIN32
namespace {

using Microsoft::WRL::ComPtr;

class ScopedComInitializer {
public:
    ScopedComInitializer() {
        hr_ = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
        ownsUninitialize_ = SUCCEEDED(hr_);
    }

    ~ScopedComInitializer() {
        if (ownsUninitialize_) {
            CoUninitialize();
        }
    }

    HRESULT status() const noexcept { return hr_; }
    bool ok() const noexcept { return SUCCEEDED(hr_) || hr_ == RPC_E_CHANGED_MODE; }

private:
    HRESULT hr_ = E_FAIL;
    bool ownsUninitialize_ = false;
};

class ScopedMfSession {
public:
    ScopedMfSession() {
        hr_ = MFStartup(MF_VERSION, MFSTARTUP_LITE);
        started_ = SUCCEEDED(hr_);
    }

    ~ScopedMfSession() {
        if (started_) {
            MFShutdown();
        }
    }

    HRESULT status() const noexcept { return hr_; }
    bool ok() const noexcept { return SUCCEEDED(hr_); }

private:
    HRESULT hr_ = E_FAIL;
    bool started_ = false;
};

QString hresultToString(HRESULT hr) {
    wchar_t* buffer = nullptr;
    const DWORD flags = FORMAT_MESSAGE_ALLOCATE_BUFFER
                        | FORMAT_MESSAGE_FROM_SYSTEM
                        | FORMAT_MESSAGE_IGNORE_INSERTS;
    const DWORD length = FormatMessageW(flags,
                                        nullptr,
                                        static_cast<DWORD>(hr),
                                        MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
                                        reinterpret_cast<LPWSTR>(&buffer),
                                        0,
                                        nullptr);
    QString message;
    if (length > 0 && buffer != nullptr) {
        message = QString::fromWCharArray(buffer, static_cast<int>(length)).trimmed();
        LocalFree(buffer);
    }
    if (message.isEmpty()) {
        message = QStringLiteral("HRESULT 0x%1").arg(QString::number(static_cast<quint32>(hr), 16).toUpper());
    }
    return message;
}

} // namespace
#endif

bool writeFramesToMp4(const QString& filePath,
                      const QVector<QImage>& frames,
                      int fps,
                      QString* errorMessage) {
    return writeStreamToMp4(filePath, int(frames.size()), fps,
                            [&frames](int i) { return frames[i]; }, errorMessage);
}

bool writeStreamToMp4(const QString& filePath, int frameCount, int fps,
                      const FrameProvider& provider, QString* errorMessage) {
#ifndef _WIN32
    Q_UNUSED(filePath);
    Q_UNUSED(frameCount);
    Q_UNUSED(provider);
    Q_UNUSED(fps);
    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("当前平台暂不支持 MP4 导出。");
    }
    return false;
#else
    if (frameCount < 1 || !provider) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("没有可导出的动画帧。");
        }
        return false;
    }
    QImage firstFrame = provider(0);
    const QSize rawFrameSize = firstFrame.size();
    if (!rawFrameSize.isValid() || rawFrameSize.width() <= 0 || rawFrameSize.height() <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("动画帧尺寸无效。");
        }
        return false;
    }
    // H.264 (YUV 4:2:0) 要求宽高为偶数；窗口尺寸常为奇数，会触发
    // MF_E_INVALIDMEDIATYPE（“为此媒体类型指定的数据无效…”）。这里统一裁成偶数兜底。
    const QSize frameSize(rawFrameSize.width() & ~1, rawFrameSize.height() & ~1);
    if (frameSize.width() <= 0 || frameSize.height() <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("动画帧尺寸过小，无法导出 MP4。");
        }
        return false;
    }
    const bool needCrop = frameSize != rawFrameSize;

    ScopedComInitializer com;
    if (!com.ok()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("COM 初始化失败：%1").arg(hresultToString(com.status()));
        }
        return false;
    }

    ScopedMfSession mf;
    if (!mf.ok()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Media Foundation 初始化失败：%1").arg(hresultToString(mf.status()));
        }
        return false;
    }

    const QString nativePath = QDir::toNativeSeparators(filePath);
    const std::wstring widePath = nativePath.toStdWString();
    const UINT32 width = static_cast<UINT32>(frameSize.width());
    const UINT32 height = static_cast<UINT32>(frameSize.height());
    const UINT32 inputStride = width * 4;
    const UINT32 fpsSafe = static_cast<UINT32>(std::clamp(fps, 1, 120));
    const UINT32 bitrate = UINT32(std::clamp<quint64>(quint64(width) * height * fpsSafe / 3,
                                                        2'000'000, 80'000'000));

    ComPtr<IMFSinkWriter> sinkWriter;
    HRESULT hr = MFCreateSinkWriterFromURL(widePath.c_str(), nullptr, nullptr, sinkWriter.GetAddressOf());
    if (FAILED(hr)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
        }
        return false;
    }

    DWORD streamIndex = 0;
    ComPtr<IMFMediaType> outputType;
    hr = MFCreateMediaType(outputType.GetAddressOf());
    if (SUCCEEDED(hr)) hr = outputType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    if (SUCCEEDED(hr)) hr = outputType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264);
    if (SUCCEEDED(hr)) hr = outputType->SetUINT32(MF_MT_AVG_BITRATE, bitrate);
    if (SUCCEEDED(hr)) hr = MFSetAttributeSize(outputType.Get(), MF_MT_FRAME_SIZE, width, height);
    if (SUCCEEDED(hr)) hr = MFSetAttributeRatio(outputType.Get(), MF_MT_FRAME_RATE, fpsSafe, 1);
    if (SUCCEEDED(hr)) hr = MFSetAttributeRatio(outputType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
    if (SUCCEEDED(hr)) hr = outputType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    if (SUCCEEDED(hr)) hr = sinkWriter->AddStream(outputType.Get(), &streamIndex);
    if (FAILED(hr)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
        }
        return false;
    }

    ComPtr<IMFMediaType> inputType;
    hr = MFCreateMediaType(inputType.GetAddressOf());
    if (SUCCEEDED(hr)) hr = inputType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    if (SUCCEEDED(hr)) hr = inputType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_ARGB32);
    if (SUCCEEDED(hr)) hr = inputType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    if (SUCCEEDED(hr)) hr = MFSetAttributeSize(inputType.Get(), MF_MT_FRAME_SIZE, width, height);
    if (SUCCEEDED(hr)) hr = MFSetAttributeRatio(inputType.Get(), MF_MT_FRAME_RATE, fpsSafe, 1);
    if (SUCCEEDED(hr)) hr = MFSetAttributeRatio(inputType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
    if (SUCCEEDED(hr)) hr = inputType->SetUINT32(MF_MT_DEFAULT_STRIDE, inputStride);
    if (SUCCEEDED(hr)) hr = sinkWriter->SetInputMediaType(streamIndex, inputType.Get(), nullptr);
    if (FAILED(hr)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
        }
        return false;
    }

    hr = sinkWriter->BeginWriting();
    if (FAILED(hr)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
        }
        return false;
    }

    for (int frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        const LONGLONG sampleTime = 10'000'000LL * frameIndex / fpsSafe;
        const LONGLONG frameDuration = 10'000'000LL * (frameIndex + 1) / fpsSafe - sampleTime;
        QImage frameImage = frameIndex == 0 ? std::move(firstFrame) : provider(frameIndex);
        if (frameImage.size() != rawFrameSize) {
            if (errorMessage) *errorMessage = QStringLiteral("无法获取相同尺寸的动画帧 %1。").arg(frameIndex + 1);
            return false;
        }
        if (needCrop) {
            frameImage = frameImage.copy(0, 0, frameSize.width(), frameSize.height());
        }
        const QImage argbImage = frameImage.convertToFormat(QImage::Format_ARGB32);
        const DWORD bufferSize = static_cast<DWORD>(argbImage.sizeInBytes());

        ComPtr<IMFMediaBuffer> mediaBuffer;
        hr = MFCreateMemoryBuffer(bufferSize, mediaBuffer.GetAddressOf());
        if (FAILED(hr)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
            }
            return false;
        }

        BYTE* dst = nullptr;
        DWORD maxLength = 0;
        DWORD currentLength = 0;
        hr = mediaBuffer->Lock(&dst, &maxLength, &currentLength);
        if (FAILED(hr) || dst == nullptr || maxLength < bufferSize) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
            }
            return false;
        }

        std::memcpy(dst, argbImage.constBits(), bufferSize);
        mediaBuffer->Unlock();
        hr = mediaBuffer->SetCurrentLength(bufferSize);
        if (FAILED(hr)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
            }
            return false;
        }

        ComPtr<IMFSample> sample;
        hr = MFCreateSample(sample.GetAddressOf());
        if (SUCCEEDED(hr)) hr = sample->AddBuffer(mediaBuffer.Get());
        if (SUCCEEDED(hr)) hr = sample->SetSampleTime(sampleTime);
        if (SUCCEEDED(hr)) hr = sample->SetSampleDuration(frameDuration);
        if (SUCCEEDED(hr)) hr = sinkWriter->WriteSample(streamIndex, sample.Get());
        if (FAILED(hr)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("MP4 视频帧写入失败：第 %1 帧，%2")
                                    .arg(frameIndex + 1)
                                    .arg(hresultToString(hr));
            }
            return false;
        }
    }

    hr = sinkWriter->Finalize();
    if (FAILED(hr)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("MP4 文件封装失败：%1").arg(hresultToString(hr));
        }
        return false;
    }
    return true;
#endif
}

} // namespace gt::exporting
