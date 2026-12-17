/*
 * Copyright (C) 2010-2023 Apple Inc. All rights reserved.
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
#include "Decoder.h"

#include "ArgumentCoders.h"
#include "Logging.h"
#include "MessageFlags.h"
#include "WebKitPlatform-Swift.h"
#include <array>
#include <stdio.h>
#include <wtf/MallocSpan.h>
#include <wtf/ObjectIdentifier.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMallocInlines.h>

namespace IPC {

static MallocSpan<uint8_t> copyBuffer(std::span<const uint8_t> buffer)
{
    auto bufferCopy = MallocSpan<uint8_t>::tryMalloc(buffer.size());
    if (!bufferCopy) {
        RELEASE_LOG_FAULT(IPC, "Decoder::copyBuffer: tryMalloc(%zu) failed", buffer.size());
        return { };
    }
    memcpySpan(bufferCopy.mutableSpan(), buffer);
    return bufferCopy;
}

bool isValidMessageFlags(uint8_t flags)
{
    return WTF::isValidOptionSet(OptionSet<MessageFlags>::fromRaw(flags));
}

// DecoderHeader.swift's isValidIdentifier(_:) is a copy of this.
// FIXME: (rdar://186220315) Swift imports no public member of a class whose destructor is protected, so DecoderHeader.swift cannot call ObjectIdentifierGenericBase::isValidIdentifier.
static_assert(!ObjectIdentifierGenericBase::isValidIdentifier(0) && !ObjectIdentifierGenericBase::isValidIdentifier(UINT64_MAX) && ObjectIdentifierGenericBase::isValidIdentifier(1));

// A stream's buffer is shared with the sender, so Swift reads a copy of the header, the first 24 bytes at most.
static DecoderHeader parseHeader(std::span<const uint8_t> buffer, bool isStream, uint64_t streamDestinationID)
{
    std::array<uint8_t, 24> bytes { };
    auto header = buffer.first(std::min(buffer.size(), bytes.size()));
    memcpySpan(std::span { bytes }, header);
    auto misalignment = std::distance(roundDownToMultipleOf<alignof(uint64_t)>(buffer.data()), buffer.data());
    return WebKitPlatform::parseMessageHeader(std::span<const uint8_t> { bytes }.first(header.size()), misalignment, isStream, streamDestinationID);
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(Decoder);

RefPtr<Decoder> Decoder::create(std::span<const uint8_t> buffer, Vector<Attachment>&& attachments)
{
    auto bufferCopy = copyBuffer(buffer);
    auto bufferCopySpan = bufferCopy.span();
    return Decoder::create(bufferCopySpan, [bufferCopy = WTF::move(bufferCopy)](auto) { }, WTF::move(attachments)); // NOLINT
}

RefPtr<Decoder> Decoder::create(std::span<const uint8_t> buffer, BufferDeallocator&& bufferDeallocator, Vector<Attachment>&& attachments)
{
    ASSERT(bufferDeallocator);
    ASSERT(!!buffer.data());
    if (!buffer.data()) [[unlikely]] {
        RELEASE_LOG_FAULT(IPC, "Decoder::create() called with a null buffer (buffer size: %zu)", buffer.size_bytes());
        return nullptr;
    }
    Ref decoder = adoptRef(*new Decoder(buffer, WTF::move(bufferDeallocator), WTF::move(attachments)));
    if (!decoder->isValid())
        return nullptr;
    return decoder;
}

Ref<Decoder> Decoder::createForStream(std::span<const uint8_t> stream, uint64_t destinationID)
{
    return adoptRef(*new Decoder(stream, destinationID));
}

Decoder::Decoder(std::span<const uint8_t> buffer, BufferDeallocator&& bufferDeallocator, Vector<Attachment>&& attachments)
    : m_buffer { buffer }
    , m_bufferPosition { m_buffer.begin() }
    , m_bufferDeallocator { WTF::move(bufferDeallocator) }
    , m_attachments { WTF::move(attachments) }
    , m_header { parseHeader(buffer, false, 0) }
    , m_isValid { !!m_buffer.data() }
{
    if (!m_header.isValid) [[unlikely]] {
        markInvalid();
        return;
    }
    m_bufferPosition = m_buffer.begin() + m_header.argumentsOffset;
}

Decoder::Decoder(std::span<const uint8_t> stream, uint64_t destinationID)
    : m_buffer { stream }
    , m_bufferPosition { m_buffer.begin() }
    , m_bufferDeallocator { nullptr }
    , m_header { parseHeader(stream, true, destinationID) }
    , m_isValid { !!m_buffer.data() }
{
    if (!m_header.isValid) [[unlikely]] {
        markInvalid();
        return;
    }
    m_bufferPosition = m_buffer.begin() + m_header.argumentsOffset;
}

Decoder::~Decoder()
{
    auto buffer = std::exchange(m_buffer, { });
    m_bufferPosition = m_buffer.begin();
    m_isValid = false;
    if (m_bufferDeallocator && !buffer.empty())
        m_bufferDeallocator(WTF::move(buffer));
}

ShouldDispatchWhenWaitingForSyncReply Decoder::shouldDispatchMessageWhenWaitingForSyncReply() const
{
    auto messageFlags = OptionSet<MessageFlags>::fromRaw(m_header.messageFlags);
    if (messageFlags.contains(MessageFlags::DispatchMessageWhenWaitingForSyncReply))
        return ShouldDispatchWhenWaitingForSyncReply::Yes;
    if (messageFlags.contains(MessageFlags::DispatchMessageWhenWaitingForUnboundedSyncReply))
        return ShouldDispatchWhenWaitingForSyncReply::YesDuringUnboundedIPC;
    return ShouldDispatchWhenWaitingForSyncReply::No;
}

bool Decoder::shouldUseFullySynchronousModeForTesting() const
{
    return OptionSet<MessageFlags>::fromRaw(m_header.messageFlags).contains(MessageFlags::UseFullySynchronousModeForTesting);
}

bool Decoder::shouldMaintainOrderingWithAsyncMessages() const
{
    return OptionSet<MessageFlags>::fromRaw(m_header.messageFlags).contains(MessageFlags::MaintainOrderingWithAsyncMessages);
}

#if PLATFORM(MAC)
void Decoder::setImportanceAssertion(ImportanceAssertion&& assertion)
{
    m_importanceAssertion = WTF::move(assertion);
}
#endif

RefPtr<Decoder> Decoder::unwrapForTesting(Decoder& decoder)
{
    ASSERT(decoder.isSyncMessage());

    auto attachments = std::exchange(decoder.m_attachments, { });

    auto wrappedMessage = decoder.decode<std::span<const uint8_t>>();
    if (!wrappedMessage)
        return nullptr;

    auto wrappedDecoder = Decoder::create(*wrappedMessage, WTF::move(attachments));
    if (!wrappedDecoder)
        return nullptr;
    wrappedDecoder->setIsAllowedWhenWaitingForSyncReplyOverride(true);
    return wrappedDecoder;
}

std::optional<Attachment> Decoder::takeLastAttachment()
{
    if (m_attachments.isEmpty()) {
        markInvalid();
        return std::nullopt;
    }
    return m_attachments.takeLast();
}

void Decoder::rewindToArguments()
{
    ASSERT(isValid());
    m_bufferPosition = m_buffer.begin() + m_header.argumentsOffset;
    m_indicesOfObjectsFailingDecoding.clear();
}

} // namespace IPC
