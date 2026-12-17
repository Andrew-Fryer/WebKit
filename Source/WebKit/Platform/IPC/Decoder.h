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

#pragma once

#include "AsyncReplyID.h"
#include "Attachment.h"
#include "MessageNames.h"
#include "ReceiverMatcher.h"
#include "SyncRequestID.h"
#include <memory>
#include <span>
#include <wtf/ArgumentCoder.h>
#include <wtf/CanBorrow.h>
#include <wtf/Function.h>
#include <wtf/HashSet.h>
#include <wtf/Markable.h>
#include <wtf/OptionSet.h>
#include <wtf/RefPtr.h>
#include <wtf/RetainPtr.h>
#include <wtf/StdLibExtras.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/ThreadSafeRefCounted.h>
#include <wtf/Vector.h>
#include <wtf/text/ASCIILiteral.h>

#if PLATFORM(MAC)
#include "ImportanceAssertion.h"
#endif

namespace IPC {

enum class MessageFlags : uint8_t;
enum class ShouldDispatchWhenWaitingForSyncReply : uint8_t;

template<typename> struct ArgumentCoder;

// The fields of a message's header, which Swift's parseMessageHeader (DecoderHeader.swift) decodes.
struct DecoderHeader {
    uint64_t destinationID { 0 };
    // The SyncRequestID (sync messages) or the AsyncReplyID (async messages with a reply). 0 means neither is present.
    uint64_t replyID { 0 };
    size_t argumentsOffset { 0 };
    MessageName messageName { MessageName::Invalid };
    uint8_t messageFlags { 0 };
    bool isValid { false };
};
static_assert(std::is_trivially_copyable_v<DecoderHeader>);

// FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation, so it names the header's bytes through this alias.
using DecoderHeaderBytes = std::span<const uint8_t>;
// FIXME: (rdar://170854276) Swift cannot spell OptionSet<MessageFlags>, so DecoderHeader.swift checks the flags through this.
bool isValidMessageFlags(uint8_t);

#ifdef __OBJC__
template<typename T> using IsObjCObject = std::enable_if_t<std::is_convertible<T *, id>::value, T *>;

template<typename T, typename = IsObjCObject<T>> Class getClass()
{
    return [T class];
}
#endif

// SWIFT_UNSAFE marks the factories and each member that reads or changes the decoding state, which another owner's thread may change; the header is fixed once made.
class Decoder : public ThreadSafeRefCounted<Decoder>, public CanBorrow {
    WTF_MAKE_TZONE_ALLOCATED(Decoder);
public:
    SWIFT_UNSAFE static RefPtr<Decoder> create(std::span<const uint8_t> buffer, Vector<Attachment>&&);
    using BufferDeallocator = Function<void(std::span<const uint8_t>)>;
    SWIFT_UNSAFE static RefPtr<Decoder> create(std::span<const uint8_t> buffer, BufferDeallocator&&, Vector<Attachment>&&);
    SWIFT_UNSAFE static Ref<Decoder> createForStream(std::span<const uint8_t> stream, uint64_t destinationID);

    ~Decoder();

    Decoder() = delete;
    Decoder(const Decoder&) = delete;
    Decoder(Decoder&&) = delete;
    Decoder& operator=(const Decoder&) = delete;
    Decoder& operator=(Decoder&&) = delete;

    const DecoderHeader& header() const LIFETIME_BOUND { return m_header; }
    // FIXME: Remove headerCopy() when Decoder::header() imports into Swift as a value, not as an UnsafePointer.
    DecoderHeader headerCopy() const { return m_header; }
    ReceiverName messageReceiverName() const { return receiverName(m_header.messageName); }
    MessageName messageName() const { return m_header.messageName; }
    uint64_t destinationID() const { return m_header.destinationID; }
    SyncRequestID syncRequestID() const { ASSERT(m_header.replyID); return SyncRequestID(m_header.replyID); }
    AsyncReplyID asyncReplyID() const { ASSERT(m_header.replyID); return AsyncReplyID(m_header.replyID); }
    bool matches(const ReceiverMatcher& matcher) const { return matcher.matches(messageReceiverName(), destinationID()); }

    bool isSyncMessage() const { return messageIsSync(messageName()); }
    bool isAsyncWithReplyMessage() const { return messageIsAsyncWithReply(messageName()); }
    bool isAsyncReplyMessage() const { return messageIsReplyToAsyncWithReply(messageName()); }

    NODELETE ShouldDispatchWhenWaitingForSyncReply shouldDispatchMessageWhenWaitingForSyncReply() const;
    bool isAllowedWhenWaitingForSyncReply() const { return messageAllowedWhenWaitingForSyncReply(messageName()) || m_isAllowedWhenWaitingForSyncReplyOverride; }
    bool isAllowedWhenWaitingForUnboundedSyncReply() const { return messageAllowedWhenWaitingForUnboundedSyncReply(messageName()); }
    NODELETE bool shouldUseFullySynchronousModeForTesting() const;
    NODELETE bool shouldMaintainOrderingWithAsyncMessages() const;

    SWIFT_UNSAFE bool wasHandled() const { return m_wasHandled; }
    SWIFT_UNSAFE void markHandled() { m_wasHandled = true; }

#if PLATFORM(MAC)
    NODELETE SWIFT_UNSAFE void setImportanceAssertion(ImportanceAssertion&&);
#endif

#if ENABLE(IPC_TESTING_API)
    SWIFT_UNSAFE bool hasErrorString() const { return !m_errorString.isNull(); }
    SWIFT_UNSAFE void setErrorString(ASCIILiteral error)
    {
        if (!hasErrorString())
            m_errorString = error;
    }
    SWIFT_UNSAFE ASCIILiteral takeErrorString() { return std::exchange(m_errorString, ASCIILiteral { nullptr }); }
#endif

    SWIFT_UNSAFE static RefPtr<Decoder> unwrapForTesting(Decoder&);

    SWIFT_UNSAFE std::span<const uint8_t> span() const { return m_isValid ? m_buffer : std::span<const uint8_t> { }; }
    SWIFT_UNSAFE size_t currentBufferOffset() const { return m_isValid ? static_cast<size_t>(std::distance(m_buffer.begin(), m_bufferPosition)) : 0; }

    [[nodiscard]] SWIFT_UNSAFE bool isValid() const { return m_isValid; }
    SWIFT_UNSAFE void markInvalid()
    {
        // Defer m_bufferDeallocator to ~Decoder() so any live span lent from this Decoder
        // (e.g. via SwiftDecoder::lentBytes() or decodeSpan()) cannot observe a use-after-free
        // while the Decoder itself is still alive.
        m_isValid = false;
        m_bufferPosition = m_buffer.end();
    }

    template<typename T>
    [[nodiscard]] SWIFT_UNSAFE std::span<const T> decodeSpan(size_t);

    template<typename T>
    [[nodiscard]] SWIFT_UNSAFE std::optional<T> decodeObject();

    template<typename T>
    SWIFT_UNSAFE Decoder& operator>>(std::optional<T>& t)
    {
        t = decode<T>();
        return *this;
    }

    template<typename T>
    SWIFT_UNSAFE std::optional<T> decode()
    {
        std::optional<T> t { ArgumentCoder<std::remove_cvref_t<T>>::decode(*this) };
        if (!t) [[unlikely]]
            markInvalid();
        return t;
    }

    SWIFT_UNSAFE std::optional<Attachment> takeLastAttachment();
    SWIFT_UNSAFE bool hasAttachments() const { return !m_attachments.isEmpty(); }

    // Rewinds to the first argument so that the message can be decoded again, for example when a stream message
    // is deferred. The attachments that have been taken are not restored.
    SWIFT_UNSAFE void rewindToArguments();

    SWIFT_UNSAFE void addIndexOfDecodingFailure(uint32_t indexOfObjectFailingDecoding) { m_indicesOfObjectsFailingDecoding.append(indexOfObjectFailingDecoding); }
    SWIFT_UNSAFE const Vector<uint32_t>& indicesOfObjectsFailingDecoding() const LIFETIME_BOUND { return m_indicesOfObjectsFailingDecoding; }

private:
    // Private, so that Swift cannot read the borrow flag off the decoding thread.
    using CanBorrow::crashIfBorrowed;

    Decoder(std::span<const uint8_t> buffer, BufferDeallocator&&, Vector<Attachment>&&);
    Decoder(std::span<const uint8_t> stream, uint64_t destinationID);

    // Private, so that the override is fixed once unwrapForTesting returns.
    void setIsAllowedWhenWaitingForSyncReplyOverride(bool value) { m_isAllowedWhenWaitingForSyncReplyOverride = value; }

    std::span<const uint8_t> m_buffer;
    std::span<const uint8_t>::iterator m_bufferPosition;
    BufferDeallocator m_bufferDeallocator;

    Vector<Attachment> m_attachments;

    DecoderHeader m_header;
    bool m_isAllowedWhenWaitingForSyncReplyOverride { false };

#if PLATFORM(MAC)
    ImportanceAssertion m_importanceAssertion;
#endif

    Vector<uint32_t> m_indicesOfObjectsFailingDecoding;

#if ENABLE(IPC_TESTING_API)
    ASCIILiteral m_errorString;
#endif
    bool m_wasHandled { false };
    bool m_isValid { false };
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

// FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation, so it hands a decoder to C++ through this.
using DecoderRefPtr = RefPtr<Decoder>;

template<>
inline std::optional<Attachment> Decoder::decode<Attachment>()
{
    return takeLastAttachment();
}

inline bool alignedBufferIsLargeEnoughToContain(size_t bufferSize, const size_t alignedBufferPosition, size_t bytesNeeded)
{
    // When bytesNeeded == 0 for the last argument and it's a variable length byte array,
    // alignedBufferPosition == bufferSize, so checking (bufferSize >= alignedBufferPosition)
    // is not an off-by-one error since (bufferSize - alignedBufferPosition) >= bytesNeeded)
    // will catch issues when bytesNeeded > 0.
    return (bufferSize >= alignedBufferPosition) && ((bufferSize - alignedBufferPosition) >= bytesNeeded);
}

template<typename T>
inline std::span<const T> Decoder::decodeSpan(size_t size)
{
    if (!m_isValid || size > std::numeric_limits<size_t>::max() / sizeof(T)) [[unlikely]]
        return { };

    const size_t alignedBufferPosition = static_cast<size_t>(std::distance(m_buffer.data(), roundUpToMultipleOf<alignof(T)>(std::to_address(m_bufferPosition))));
    const size_t bytesNeeded = size * sizeof(T);
    if (!alignedBufferIsLargeEnoughToContain(m_buffer.size_bytes(), alignedBufferPosition, bytesNeeded)) [[unlikely]] {
        markInvalid();
        return { };
    }

    m_bufferPosition = m_buffer.begin() + alignedBufferPosition + bytesNeeded;
    return spanReinterpretCast<const T>(m_buffer.subspan(alignedBufferPosition, bytesNeeded));
}

template<typename T>
inline std::optional<T> Decoder::decodeObject()
{
    static_assert(std::is_trivially_copyable_v<T>);

    auto data = decodeSpan<T>(1);
    if (!data.data())
        return std::nullopt;

    return data[0];
}

} // namespace IPC
