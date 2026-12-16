/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "SwiftCoding.h"

#if ENABLE(SWIFT_IPC_RECEIVERS)

#include "GeneratedSerializers.h"
#include <WebCore/ClientOrigin.h>
#include <WebCore/ColorSpace.h>
#include <WebCore/ImageBufferFormat.h>
#include <WebCore/ImageBufferResourceLimits.h>
#include <WebCore/MediaConstraints.h>
#include <WebCore/MediaConstraintsEvaluation.h>
#include <WebCore/Path.h>
#include <WebCore/PathImpl.h>
#include <WebCore/PathSegment.h>
#include <WebCore/SharedBuffer.h>
#include <WebCore/TrackInfo.h>

namespace IPC {

WebCore::SharedBuffer* SwiftDecoder::decodeSharedBuffer()
{
    auto buffer = borrowed().decode<Ref<WebCore::SharedBuffer>>();
    if (!buffer) [[unlikely]]
        return nullptr;
    return &buffer->leakRef();
}

WebCore::VideoInfo* SwiftDecoder::decodeVideoInfo()
{
    auto info = borrowed().decode<Ref<WebCore::VideoInfo>>();
    if (!info) [[unlikely]]
        return nullptr;
    return &info->leakRef();
}

WebCore::PathImpl* SwiftDecoder::decodePathImpl()
{
    auto path = borrowed().decode<Ref<WebCore::PathImpl>>();
    if (!path) [[unlikely]]
        return nullptr;
    return &path->leakRef();
}

bool SwiftDecoder::decodeImageBufferFormat(WebCore::ImageBufferFormat& format)
{
    auto decoded = borrowed().decode<WebCore::ImageBufferFormat>();
    if (!decoded) [[unlikely]]
        return false;
    format = *decoded;
    return true;
}

bool SwiftDecoder::decodeImageBufferResourceLimits(WebCore::ImageBufferResourceLimits& limits)
{
    auto decoded = borrowed().decode<WebCore::ImageBufferResourceLimits>();
    if (!decoded) [[unlikely]]
        return false;
    limits = *decoded;
    return true;
}

bool SwiftDecoder::decodeClientOrigin(WebCore::ClientOrigin& origin)
{
    auto decoded = borrowed().decode<WebCore::ClientOrigin>();
    if (!decoded) [[unlikely]]
        return false;
    origin = WTF::move(*decoded);
    return true;
}

std::optional<WebCore::DOMCacheIdentifier> SwiftDecoder::decodeDOMCacheIdentifier()
{
    return borrowed().decode<WebCore::DOMCacheIdentifier>();
}

bool SwiftDecoder::decodeCacheInfos(WebCore::DOMCacheEngine::CacheInfos& infos)
{
    auto decoded = borrowed().decode<WebCore::DOMCacheEngine::CacheInfos>();
    if (!decoded) [[unlikely]]
        return false;
    infos = WTF::move(*decoded);
    return true;
}

bool SwiftDecoder::decodeString(String& string)
{
    auto decoded = borrowed().decode<String>();
    if (!decoded) [[unlikely]]
        return false;
    string = WTF::move(*decoded);
    return true;
}

#if ENABLE(MEDIA_STREAM)
WebCore::CaptureConstraints* SwiftDecoder::decodeCaptureConstraints()
{
    auto constraints = borrowed().decode<WebCore::MediaConstraints>();
    if (!constraints) [[unlikely]]
        return nullptr;
    return WebCore::CaptureConstraints::create(WTF::move(*constraints));
}
#endif

SwiftReplyEncoder* SwiftReplyEncoder::createForMessage(Connection& connection, MessageName name, uint64_t destinationID)
{
    return &adoptRef(*new SwiftReplyEncoder(connection, makeUniqueRef<Encoder>(name, destinationID), nullptr)).leakRef();
}

SwiftReplyEncoder* SwiftReplyEncoder::createForAsyncMessage(Connection& connection, MessageName name, uint64_t destinationID, bool replyCanDispatchOutOfOrder)
{
    auto encoder = makeUniqueRef<Encoder>(name, destinationID);
    auto replyID = Connection::AsyncReplyID::generate();
    encoder.get() << replyID;
    return &adoptRef(*new SwiftReplyEncoder(connection, WTF::move(encoder), replyID, replyCanDispatchOutOfOrder)).leakRef();
}

SwiftAsyncReply::SwiftAsyncReply(RefPtr<Lend>&& lend)
    : m_lend(WTF::move(lend))
{
}

SwiftAsyncReply::~SwiftAsyncReply() = default;

bool SwiftReplyEncoder::sendWithAsyncReply(SwiftAsyncReplyHandler&& completionHandler)
{
    RELEASE_ASSERT(m_connection && m_asyncMessageReplyID);
    auto encoder = std::exchange(m_encoder, nullptr);
    RELEASE_ASSERT(encoder);
    // A completion handler made in Swift asserts that it is called on its own thread, but the connection calls this one
    // on any thread (AnyThread), so the handler below calls its function directly.
    Connection::AsyncReplyHandler handler {
        { [function = WTF::adopt(completionHandler.leak())](Connection*, Decoder* decoder) mutable {
            if (!decoder || !decoder->isValid()) {
                function(SwiftAsyncReply { nullptr });
                return;
            }
            NonEscapableBorrowLender<SwiftDecoder> swiftDecoderLender { *decoder };
            Ref lend = SwiftAsyncReply::Lend::create(swiftDecoderLender.view());
            function(SwiftAsyncReply { lend.copyRef() });
            // The lender crashes at the end of the lend if a view is still alive, so the lend ends first.
            lend->end();
        }, CompletionHandlerCallThread::AnyThread },
        m_asyncMessageReplyID,
        m_replyCanDispatchOutOfOrder
    };
    // As sendWithAsyncReply() does, the connection calls the handler without a decoder when it is not sent.
    return m_connection->sendMessageWithAsyncReply(makeUniqueRefFromNonNullUniquePtr(WTF::move(encoder)), WTF::move(handler), { }) == Error::NoError;
}

SwiftReplyEncoder* SwiftReplyEncoder::createForRecordedMessage(MessageName name)
{
    return &adoptRef(*new SwiftReplyEncoder(makeUniqueRef<Encoder>(name, 0))).leakRef();
}

void SwiftReplyEncoder::encodeSharedBuffer(const WebCore::SharedBuffer& buffer)
{
    // A reply holding a SharedBuffer is not stream encodable.
    RELEASE_ASSERT(!m_inStream);
    outOfStreamEncoder() << buffer;
}

#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT)
CGPathRef decodeCGRendererPath(SwiftDecoder& decoder, CGRendererPathFacts& facts, bool computesFastBoundingRect, CGContextRef clipContext, bool& addedToClipContextPath)
{
    addedToClipContextPath = false;
    auto segments = decoder.borrowed().decode<Vector<WebCore::PathSegment, 16>>();
    if (!segments) [[unlikely]] {
        facts = { };
        return nullptr;
    }
    if (clipContext) {
        addedToClipContextPath = CGRendererAddSegmentsToContextPath(clipContext, segments->span(), facts);
        return nullptr;
    }
    return CGRendererCreatePathOfSegments(segments->span(), facts, computesFastBoundingRect);
}

bool SwiftDecoder::decodeCGRendererPathSegment(CGRendererPathSegment& values)
{
    auto segment = borrowed().decode<WebCore::PathSegment>();
    if (!segment) [[unlikely]]
        return false;
    values = CGRendererPathSegmentValues(*segment);
    return true;
}

void SwiftReplyEncoder::encodeCGRendererPathSegment(CGRendererPathSegment values)
{
    auto segment = CGRendererPathSegmentFromValues(values);
    if (m_inStream) {
        streamEncoder() << segment;
        return;
    }
    outOfStreamEncoder() << segment;
}

void SwiftReplyEncoder::encodeCGRendererPath(CGPathRef platformPath, CGRendererPathFacts facts)
{
    WebCore::Path path;
    if (platformPath)
        path = CGRendererPathOfPlatformPath(platformPath);
    else if (facts.segmentCount == 1)
        path = WebCore::Path { CGRendererPathSegmentFromValues(facts.segment) };
    if (m_inStream) {
        streamEncoder() << path;
        return;
    }
    outOfStreamEncoder() << path;
}
#endif

void SwiftReplyEncoder::encodeVideoInfo(const WebCore::VideoInfo& info)
{
    RELEASE_ASSERT(!m_inStream);
    outOfStreamEncoder() << info;
}

void SwiftReplyEncoder::encodePathImpl(const WebCore::PathImpl& path)
{
    if (m_inStream) {
        streamEncoder() << path;
        return;
    }
    outOfStreamEncoder() << path;
}

void SwiftReplyEncoder::encodeImageBufferFormat(const WebCore::ImageBufferFormat& format)
{
    if (m_inStream) {
        streamEncoder() << format;
        return;
    }
    outOfStreamEncoder() << format;
}

void SwiftReplyEncoder::encodeClientOrigin(const WebCore::ClientOrigin& origin)
{
    encodeWithArgumentCoder(origin);
}

void SwiftReplyEncoder::encodeDOMCacheIdentifier(const WebCore::DOMCacheIdentifier& identifier)
{
    encodeWithArgumentCoder(identifier);
}

void SwiftReplyEncoder::encodeCacheInfos(const WebCore::DOMCacheEngine::CacheInfos& infos)
{
    encodeWithArgumentCoder(infos);
}

void SwiftReplyEncoder::encodeString(const String& string)
{
    encodeWithArgumentCoder(string);
}

void SwiftReplyEncoder::encodeImageBufferResourceLimits(const WebCore::ImageBufferResourceLimits& limits)
{
    // ImageBufferResourceLimits is not stream encodable.
    RELEASE_ASSERT(!m_inStream);
    outOfStreamEncoder() << limits;
}

#if ENABLE(MEDIA_STREAM)
void SwiftReplyEncoder::encodeCaptureConstraints(const WebCore::CaptureConstraints& constraints)
{
    RELEASE_ASSERT(!m_inStream);
    outOfStreamEncoder() << constraints.constraints();
}
#endif

#if USE(CG)
void encodeColorSpace(SwiftReplyEncoder& encoder, CGColorSpaceRef colorSpace)
{
    encoder.encodeWithArgumentCoder(WebCore::ColorSpace { RetainPtr { colorSpace } });
}
#endif

} // namespace IPC

#endif // ENABLE(SWIFT_IPC_RECEIVERS)
