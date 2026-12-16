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

#pragma once

#include "Connection.h"
#include "Decoder.h"
#include "Encoder.h"
#include "StreamConnectionEncoder.h"
#include "StreamConnectionWorkQueue.h"
#include "StreamServerConnection.h"
#include <WebCore/DOMCacheEngine.h>
#include <WebCore/DOMCacheIdentifier.h>
#include <WebCore/SharedBuffer.h>
#include <WebCore/TrackInfo.h>
#include <concepts>
#include <type_traits>
#include <wtf/EscapableByteSpan.h>
#include <wtf/NonEscapableBorrow.h>
#include <wtf/Noncopyable.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/ThreadSafeRefCounted.h>
#include <wtf/UniqueRef.h>
#include <wtf/WeakPtr.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/unicode/CharacterNames.h>

#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT)
#include <WebCore/CGRendererSwiftBridge.h>
#endif

#if OS(DARWIN)
#include <wtf/MachSendRight.h>
#endif

#if USE(CG)
typedef struct CGColorSpace* CGColorSpaceRef;
#endif

namespace WebCore {
class CaptureConstraints;
struct ClientOrigin;
struct ImageBufferResourceLimits;
struct ImageBufferFormat;
class PathImpl;
}

namespace IPC {

// Writes the UTF-8 form of Latin-1 characters to utf8, which must have room for twice as many bytes, so that
// Swift can make a String of them without converting one character at a time. Returns the length written.
inline size_t writeUTF8ForLatin1Characters(std::span<const Latin1Character> characters, std::span<uint8_t> utf8)
{
    RELEASE_ASSERT(utf8.size() / 2 >= characters.size());
    if (charactersAreAllASCII(characters)) {
        memcpySpan(utf8, asByteSpan(characters));
        return characters.size();
    }
    size_t length = 0;
    for (auto character : characters) {
        if (isASCII(character))
            utf8[length++] = character;
        else {
            utf8[length++] = 0xC0 | (character >> 6);
            utf8[length++] = 0x80 | (character & 0x3F);
        }
    }
    return length;
}

// Writes the UTF-8 form of UTF-16 code units to utf8, which must have room for three times as many bytes, so that
// Swift can make a String of them without transcoding one code unit at a time. An unpaired surrogate becomes
// U+FFFD, as a Swift String can't hold one. Returns the length written.
inline size_t writeUTF8ForUTF16Characters(std::span<const char16_t> characters, std::span<uint8_t> utf8)
{
    RELEASE_ASSERT(utf8.size() / 3 >= characters.size());
    auto isLeadSurrogate = [](char32_t character) {
        return (character & 0xFFFFFC00) == 0xD800;
    };
    auto isTrailSurrogate = [](char32_t character) {
        return (character & 0xFFFFFC00) == 0xDC00;
    };
    size_t length = 0;
    for (size_t index = 0; index < characters.size(); ++index) {
        char32_t character = characters[index];
        if (isLeadSurrogate(character) && index + 1 < characters.size() && isTrailSurrogate(characters[index + 1]))
            character = 0x10000 + ((character - 0xD800) << 10) + (characters[++index] - 0xDC00);
        else if (isLeadSurrogate(character) || isTrailSurrogate(character))
            character = replacementCharacter;
        if (character < 0x80)
            utf8[length++] = character;
        else if (character < 0x800) {
            utf8[length++] = 0xC0 | (character >> 6);
            utf8[length++] = 0x80 | (character & 0x3F);
        } else if (character < 0x10000) {
            utf8[length++] = 0xE0 | (character >> 12);
            utf8[length++] = 0x80 | ((character >> 6) & 0x3F);
            utf8[length++] = 0x80 | (character & 0x3F);
        } else {
            utf8[length++] = 0xF0 | (character >> 18);
            utf8[length++] = 0x80 | ((character >> 12) & 0x3F);
            utf8[length++] = 0x80 | ((character >> 6) & 0x3F);
            utf8[length++] = 0x80 | (character & 0x3F);
        }
    }
    return length;
}

// What the generated Swift dispatch of a message to a stream receiver whose state C++ lends did with the message: handled
// it, declined it, for the lender to handle once the state is no longer lent, or found it invalid.
enum class SwiftLentStateDispatch : uint8_t { Handled, Declined, Invalid };

// The element spans of the arrays generated Swift decodes in one call, named so that Swift sees them as MutableSpan.
using MutableSpanUInt16 = std::span<uint16_t>;
using MutableSpanUInt32 = std::span<uint32_t>;
// The 64-bit spans name unsigned long long and long long, which Swift imports as UInt64 and Int64 everywhere: where
// uint64_t is unsigned long (LP64 Linux), std::span<uint64_t> is MutableSpan<UInt>, which SwiftCoding.swift's
// MutableSpan<UInt64> does not convert to. The elements' size and alignment, and so the bytes decoded, are uint64_t's.
// FIXME: Name uint64_t and int64_t once the importer does (KIT docs/interop-limitations.md, "`uint64_t` in a template
// argument imports as `UInt` on LP64 Linux, and `int64_t` as `Int`").
static_assert(sizeof(unsigned long long) == sizeof(uint64_t) && alignof(unsigned long long) == alignof(uint64_t));
using MutableSpanUInt64 = std::span<unsigned long long>;
using MutableSpanInt8 = std::span<int8_t>;
using MutableSpanInt16 = std::span<int16_t>;
using MutableSpanInt32 = std::span<int32_t>;
using MutableSpanInt64 = std::span<long long>;
using MutableSpanFloat = std::span<float>;
using MutableSpanDouble = std::span<double>;

class LentBytes;

// Where the bytes of a std::span<const uint8_t> argument lie in their message, which SwiftDecoder decodes past so that
// generated Swift can decode the arguments after them before it lends them, with SwiftDecoder::lentBytes().
class LentBytesPosition {
public:
    LentBytesPosition() = default;

private:
    friend class SwiftDecoder;
    friend class LentBytes;

    LentBytesPosition(size_t offset, size_t size)
        : m_offset(offset)
        , m_size(size)
    {
    }

    size_t m_offset { 0 };
    size_t m_size { 0 };
};

class SwiftDecoder;

#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT)
// Decodes a WebCore::Path as C++ decodes it, a Vector of its segments, and returns the CGPath that Path makes of more than one,
// which the caller owns, with what the CG renderer asks of the path besides: its fast bounds only if computesFastBoundingRect.
// With a clipContext, for a clip, it adds the segments of a path of more than one to that context's path instead, and returns
// null with addedToClipContextPath. A free function, since Swift takes what a C++ method returns as unretained whatever its
// annotation. Null for a path of no segment or one, and for a malformed one, which invalidates the decoder.
CGPathRef _Nullable decodeCGRendererPath(SwiftDecoder&, CGRendererPathFacts&, bool computesFastBoundingRect, CGContextRef _Nullable clipContext, bool& addedToClipContextPath) CF_RETURNS_RETAINED;
#endif

// The primitive decoders of the Decoder of a message whose Swift receiver takes Swift types, lent to
// generated Swift. A failed decode returns false and invalidates the decoder. Values are returned
// through out parameters because Swift would import std::optional<uint64_t> as Optional<UInt> on Linux.
class SwiftDecoder : public NonEscapableBorrow<Decoder> {
public:
    [[nodiscard]] bool decodeBool(bool& value) { return decode(value); }
    [[nodiscard]] bool decodeUInt8(uint8_t& value) { return decode(value); }
    [[nodiscard]] bool decodeUInt16(uint16_t& value) { return decode(value); }
    [[nodiscard]] bool decodeUInt32(uint32_t& value) { return decode(value); }
    [[nodiscard]] bool decodeUInt64(uint64_t& value) { return decode(value); }
    [[nodiscard]] bool decodeInt8(int8_t& value) { return decode(value); }
    [[nodiscard]] bool decodeInt16(int16_t& value) { return decode(value); }
    [[nodiscard]] bool decodeInt32(int32_t& value) { return decode(value); }
    [[nodiscard]] bool decodeInt64(int64_t& value) { return decode(value); }
    [[nodiscard]] bool decodeFloat(float& value) { return decode(value); }
    [[nodiscard]] bool decodeDouble(double& value) { return decode(value); }

    // Decode values.size() values as Decoder::decodeSpan decodes a Vector's elements of a trivially copyable type,
    // in one call rather than one per element.
    [[nodiscard]] bool decodeUInt8s(WTF::MutableSpanUInt8 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeUInt16s(MutableSpanUInt16 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeUInt32s(MutableSpanUInt32 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeUInt64s(MutableSpanUInt64 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeInt8s(MutableSpanInt8 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeInt16s(MutableSpanInt16 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeInt32s(MutableSpanInt32 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeInt64s(MutableSpanInt64 values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeFloats(MutableSpanFloat values NOESCAPE) { return decodeSpan(values); }
    [[nodiscard]] bool decodeDoubles(MutableSpanDouble values NOESCAPE) { return decodeSpan(values); }

    // Decodes bytes.size() bytes as Decoder::decodeSpan decodes the elements of a span of a trivially copyable type of that
    // alignment (1, 2, 4 or 8), whose size is a multiple of it, for Swift to copy such a span into memory of its own.
    [[nodiscard]] bool decodeBytes(WTF::MutableSpanUInt8 bytes NOESCAPE, size_t alignment)
    {
        switch (alignment) {
        case 1:
            return decodeBytesAs<uint8_t>(bytes);
        case 2:
            return decodeBytesAs<uint16_t>(bytes);
        case 4:
            return decodeBytesAs<uint32_t>(bytes);
        case 8:
            return decodeBytesAs<uint64_t>(bytes);
        default:
            borrowed().markInvalid();
            return false;
        }
    }

#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT)
    // Decodes a WebCore::PathSegment as C++ decodes it, into the plain values that the CG renderer takes of it
    // (CGRendererPathSegmentValues()), in one call. A malformed one returns false and invalidates the decoder.
    [[nodiscard]] bool decodeCGRendererPathSegment(CGRendererPathSegment&);
#endif

    // Aligns the decoder as Decoder::decodeSpan aligns elementCount contiguous integers of elementSize
    // (1, 2, 4 or 8) bytes, even when elementCount is 0, and checks they are all there, so they can be
    // decoded one at a time.
    [[nodiscard]] bool beginArray(size_t elementCount, size_t elementSize)
    {
        auto& decoder = borrowed();
        bool aligned = [&] {
            switch (elementSize) {
            case 1:
                return !!decoder.decodeSpan<uint8_t>(0).data();
            case 2:
                return !!decoder.decodeSpan<uint16_t>(0).data();
            case 4:
                return !!decoder.decodeSpan<uint32_t>(0).data();
            case 8:
                return !!decoder.decodeSpan<uint64_t>(0).data();
            default:
                return false;
            }
        }();
        if (!aligned || elementCount > remainingByteCount() / elementSize) [[unlikely]] {
            decoder.markInvalid();
            return false;
        }
        return true;
    }

    // Decodes characterCount Latin-1 characters as String's decoder decodes an 8-bit string's, writing their
    // UTF-8 form to utf8, which must have room for twice as many bytes, and its length to utf8Length.
    [[nodiscard]] bool decodeLatin1Characters(size_t characterCount, WTF::MutableSpanUInt8 utf8 NOESCAPE, size_t& utf8Length)
    {
        auto& decoder = borrowed();
        auto characters = decoder.decodeSpan<Latin1Character>(characterCount);
        if (!characters.data() || utf8.size() / 2 < characters.size()) [[unlikely]] {
            decoder.markInvalid();
            return false;
        }
        utf8Length = writeUTF8ForLatin1Characters(characters, utf8);
        return true;
    }

    // Decodes characterCount UTF-16 code units as String's decoder decodes a 16-bit string's, writing their UTF-8
    // form to utf8, which must have room for three times as many bytes, and its length to utf8Length.
    [[nodiscard]] bool decodeUTF16Characters(size_t characterCount, WTF::MutableSpanUInt8 utf8 NOESCAPE, size_t& utf8Length)
    {
        auto& decoder = borrowed();
        auto characters = decoder.decodeSpan<char16_t>(characterCount);
        if (!characters.data() || utf8.size() / 3 < characters.size()) [[unlikely]] {
            decoder.markInvalid();
            return false;
        }
        utf8Length = writeUTF8ForUTF16Characters(characters, utf8);
        return true;
    }

    // Decodes a C++-decoded value (IPCCoding.CxxDecoded in Swift) with its own ArgumentCoder. Returns null if
    // it is malformed.
    WebCore::SharedBuffer* WTF_NULLABLE decodeSharedBuffer() SWIFT_RETURNS_RETAINED;
    WebCore::VideoInfo* WTF_NULLABLE decodeVideoInfo() SWIFT_RETURNS_RETAINED;
    WebCore::PathImpl* WTF_NULLABLE decodePathImpl() SWIFT_RETURNS_RETAINED;
    [[nodiscard]] bool decodeImageBufferFormat(WebCore::ImageBufferFormat&);
    [[nodiscard]] bool decodeImageBufferResourceLimits(WebCore::ImageBufferResourceLimits&);
    [[nodiscard]] bool decodeClientOrigin(WebCore::ClientOrigin&);
    std::optional<WebCore::DOMCacheIdentifier> decodeDOMCacheIdentifier();
    [[nodiscard]] bool decodeCacheInfos(WebCore::DOMCacheEngine::CacheInfos&);
    [[nodiscard]] bool decodeString(String&);
#if ENABLE(MEDIA_STREAM)
    // A WebCore::MediaConstraints, as the WebCore::CaptureConstraints that Swift reads it through. Sending: the holder is
    // new, and Swift has its only reference, so dispatch can send it to a handler on the main actor.
    WebCore::CaptureConstraints* WTF_NULLABLE decodeCaptureConstraints() SWIFT_RETURNS_RETAINED __attribute__((swift_attr("sending")));
#endif

#if OS(DARWIN)
    // Takes the next attachment, as C++ decodes a MachSendRight, and gives its send right to the caller, which must
    // deallocate it or send it on: in Swift, the IPCTypes.MachSendRight that owns it. If there is none, invalidates the
    // decoder and returns MACH_PORT_NULL, which a valid message may also carry.
    SWIFT_UNSAFE mach_port_t takeSendRight()
    {
        auto sendRight = borrowed().template decode<MachSendRight>();
        return sendRight ? sendRight->leakSendRight() : MACH_PORT_NULL;
    }
#endif

    // Decodes past a std::span<const uint8_t>, as its ArgumentCoder does, and stores where its bytes are.
    [[nodiscard]] bool decodeLentBytesPosition(LentBytesPosition& position)
    {
        auto& decoder = borrowed();
        auto bytes = decoder.decode<std::span<const uint8_t>>();
        if (!bytes)
            return false;
        position = { decoder.currentBufferOffset() - bytes->size(), bytes->size() };
        return true;
    }

    // Lends the bytes at that position, for as long as this decoder is lent.
    LentBytes lentBytes(const LentBytesPosition&) const LIFETIME_BOUND;

    size_t remainingByteCount() const
    {
        auto& decoder = borrowed();
        size_t size = decoder.span().size();
        size_t offset = decoder.currentBufferOffset();
        return offset < size ? size - offset : 0;
    }

    bool isValid() const { return borrowed().isValid(); }
    void markInvalid() { borrowed().markInvalid(); }
    uint64_t destinationID() const { return borrowed().destinationID(); }

private:
    friend class NonEscapableBorrowLender<SwiftDecoder>;
    template<typename> friend class CxxDecodedArgument;
#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT)
    friend CGPathRef _Nullable decodeCGRendererPath(SwiftDecoder&, CGRendererPathFacts&, bool computesFastBoundingRect, CGContextRef _Nullable clipContext, bool& addedToClipContextPath);
#endif

    explicit SwiftDecoder(NonEscapableBorrowLease<Decoder>& lease LIFETIME_BOUND)
        : NonEscapableBorrow(lease)
    {
    }

    template<typename T> [[nodiscard]] bool decode(T& value)
    {
        auto decoded = borrowed().decode<T>();
        if (!decoded)
            return false;
        value = *decoded;
        return true;
    }

    template<typename Unit> [[nodiscard]] bool decodeBytesAs(std::span<uint8_t> bytes)
    {
        if (bytes.size() % sizeof(Unit)) [[unlikely]] {
            borrowed().markInvalid();
            return false;
        }
        auto decoded = borrowed().decodeSpan<Unit>(bytes.size() / sizeof(Unit));
        if (!decoded.data())
            return false;
        memcpySpan(bytes, asBytes(decoded));
        return true;
    }

    template<typename T> [[nodiscard]] bool decodeSpan(std::span<T> values)
    {
        static_assert(std::is_trivially_copyable_v<T> && !std::is_same_v<T, bool>);
        auto decoded = borrowed().decodeSpan<T>(values.size());
        if (!decoded.data())
            return false;
        memcpySpan(values, decoded);
        return true;
    }
} SWIFT_VIEW SWIFT_SAFE; // As NonEscapableBorrow is: it holds no other pointer.

// The bytes of a std::span<const uint8_t> argument of a message, lent to its Swift handler while the message is
// dispatched. They are in the message's buffer, so Swift reaches them only by copying them, and uses only its copy.
//
// Like SwiftDecoder, this reaches the decoder only through the lease of its lend, so using it, or a copy of it, after
// the dispatch, or on another thread, crashes; it holds no pointer to the bytes. Swift has no way to keep a pointer
// to them either: copyTo() writes them into memory the caller owns, and span() is only for C++.
class LentBytes : public NonEscapableBorrow<Decoder> {
public:
    size_t size() const { return bytes().size(); }

    // Copies the bytes into destination, which must be exactly as large.
    void copyTo(WTF::MutableSpanUInt8 destination NOESCAPE) const
    {
        auto source = bytes();
        RELEASE_ASSERT(destination.size() == source.size());
        memcpySpan(destination, source);
    }

    // One of the bytes, for copying them one at a time where Swift has no MutableSpan.
    uint8_t byteAt(size_t index) const
    {
        auto source = bytes();
        RELEASE_ASSERT(index < source.size());
        return source[index];
    }

#if !defined(__swift__)
    // For C++ that a Swift handler passes this to, during the call: the bytes, which last as long as the lend.
    std::span<const uint8_t> span() const LIFETIME_BOUND { return bytes(); }
#endif

private:
    friend class SwiftDecoder;

    LentBytes(const SwiftDecoder& decoder LIFETIME_BOUND, const LentBytesPosition& position)
        : NonEscapableBorrow(decoder)
        , m_offset(position.m_offset)
        , m_size(position.m_size)
    {
    }

    // As ArgumentCoder<std::span> decodes them: no bytes are an empty span with no data, which callers such as ANGLE's
    // robust entry points tell apart from a zero-length buffer.
    std::span<const uint8_t> bytes() const
    {
        auto buffer = borrowed().span();
        RELEASE_ASSERT(m_offset <= buffer.size() && m_size <= buffer.size() - m_offset);
        if (!m_size)
            return { };
        return buffer.subspan(m_offset, m_size);
    }

    size_t m_offset;
    size_t m_size;
} SWIFT_VIEW SWIFT_SAFE; // As NonEscapableBorrow is: it holds no other pointer.

inline LentBytes SwiftDecoder::lentBytes(const LentBytesPosition& position) const
{
    return LentBytes { *this, position };
}

// An argument of a message whose Swift receiver takes Swift types, which has no Swift form yet, so its own ArgumentCoder
// decodes it into this holder. Generated Swift passes the holder to the receiver, which passes it on to the C++ that
// takes the value, once. It uses ThreadSafeRefCounted because decode() returns it as `sending` across concurrency domains,
// and has its own Swift annotation, not ThreadSafeRefCounted's, so that Swift calls its swiftDeref().
template<typename T>
class CxxDecodedArgument final : public ThreadSafeRefCounted<CxxDecodedArgument<T>> {
public:
    // Null if the argument is malformed. Sending: the holder is new, and Swift has its only reference, so dispatch can send
    // it to a handler that runs in a Task.
    static CxxDecodedArgument* WTF_NULLABLE decode(SwiftDecoder& decoder) SWIFT_RETURNS_RETAINED __attribute__((swift_attr("sending")))
    {
        auto value = decoder.borrowed().template decode<T>();
        if (!value)
            return nullptr;
        // Swift emits decode() and swiftDeref(), and some Swift compilers don't emit ThreadSafeRefCounted's inline
        // operator delete, which a new-expression or a delete-expression would reference, so these allocate and free
        // with fastMalloc() and fastFree(), as that operator delete does.
        auto* argument = ::new (WTF::fastMalloc(sizeof(CxxDecodedArgument))) CxxDecodedArgument(WTF::move(*value));
        return &adoptRef(*argument).leakRef();
    }

#ifdef __swift__
    // Swift's release, which frees with fastFree() as decode() allocates. Unsafe: an extra call frees an object that Swift
    // still uses.
    SWIFT_UNSAFE void swiftDeref() const
    {
        if (!this->derefBase())
            return;
        auto* argument = const_cast<CxxDecodedArgument*>(this);
        argument->~CxxDecodedArgument();
        WTF::fastFree(argument);
    }
#endif

    // The value, the first time.
    std::optional<T> take() { return std::exchange(m_value, std::nullopt); }

private:
    explicit CxxDecodedArgument(T&& value)
        : m_value(WTF::move(value))
    {
    }

    std::optional<T> m_value;
} SWIFT_SHARED_REFERENCE(.swiftRef, .swiftDeref) SWIFT_RETURNED_AS_UNRETAINED_BY_DEFAULT;

// Takes the String of a C++-decoded argument into `string`, for Swift, which can't call the class template's members. False
// if it was taken.
inline bool takeCxxDecodedString(CxxDecodedArgument<String>& argument, String& string)
{
    auto value = argument.take();
    if (!value)
        return false;
    string = WTF::move(*value);
    return true;
}

// The reply to a message that Swift sent with SwiftReplyEncoder::sendWithAsyncReply(). It lends the reply's decoder for
// the completion handler's call only: decoder() crashes after the call.
class SwiftAsyncReply {
    WTF_MAKE_NONCOPYABLE(SwiftAsyncReply);
public:
    SwiftAsyncReply(SwiftAsyncReply&&) = default;
    // Out of line, as it may free the lend: some Swift compilers don't emit ThreadSafeRefCounted's inline operator delete.
    ~SwiftAsyncReply();

    // False for a reply that was cancelled or is invalid, or for a message that was not sent.
    bool hasDecoder() const { return !!m_lend; }

    SwiftDecoder decoder() const LIFETIME_BOUND
    {
        RELEASE_ASSERT(m_lend);
        return m_lend->decoder();
    }

private:
    friend class SwiftReplyEncoder;

    // A copy of the lender's view of the decoder, cleared before the lend ends. Read only on the lender's thread, where
    // the completion handler runs.
    class Lend final : public ThreadSafeRefCounted<Lend> {
    public:
        static Ref<Lend> create(const SwiftDecoder& decoder) { return adoptRef(*new Lend(decoder)); }

        SwiftDecoder decoder() const
        {
            RELEASE_ASSERT(m_decoder);
            return *m_decoder;
        }

        void end() { m_decoder = std::nullopt; }

    private:
        explicit Lend(const SwiftDecoder& decoder)
            : m_decoder(decoder)
        {
        }

        std::optional<SwiftDecoder> m_decoder;
    };

    explicit SwiftAsyncReply(RefPtr<Lend>&&);

    RefPtr<Lend> m_lend;
} SWIFT_NONSENDABLE;

// The completion handler of a message that Swift sent with a reply, made in Swift from a closure. The connection calls it
// on any thread, as it calls a C++ sender's.
using SwiftAsyncReplyHandler = CompletionHandler<void(SwiftAsyncReply&&)>;

// The reply to a message whose Swift receiver takes Swift types, which generated Swift encodes and sends.
// Cancelling it, or dropping it unsent, sends the default reply that cancelling a C++ handler's
// completion handler would.
//
// The Synchronous reply to a stream message goes into the stream buffer, as StreamServerConnection::sendSyncReply()
// puts a C++ handler's, unless it doesn't fit. Then send() returns false, and generated Swift encodes the reply a
// second time, out of stream, and sends it again. Such a reply can only be used while its message is being
// dispatched.
class SwiftReplyEncoder final : public ThreadSafeRefCounted<SwiftReplyEncoder> {
public:
    using DefaultReplyEncoder = void (*)(Encoder&);

    static Ref<SwiftReplyEncoder> create(Connection& connection, UniqueRef<Encoder>&& encoder, DefaultReplyEncoder encodeDefaultReply)
    {
        return adoptRef(*new SwiftReplyEncoder(connection, WTF::move(encoder), encodeDefaultReply));
    }

    // The reply to an asynchronous message, whose Encoder is made only when the reply is encoded or sent, so a reply that
    // waits for its handler holds no encoder.
    static Ref<SwiftReplyEncoder> createForAsyncReply(Connection& connection, MessageName replyName, uint64_t replyID, DefaultReplyEncoder encodeDefaultReply)
    {
        return adoptRef(*new SwiftReplyEncoder(connection, replyName, replyID, encodeDefaultReply));
    }

    static Ref<SwiftReplyEncoder> createForStreamSyncReply(StreamServerConnection& connection, Connection::SyncRequestID syncRequestID, bool isReplyStreamEncodable, DefaultReplyEncoder encodeDefaultReply)
    {
        return adoptRef(*new SwiftReplyEncoder(connection, syncRequestID, isReplyStreamEncodable, encodeDefaultReply));
    }

    // The encoder of a message that Swift sends to destinationID on connection, with the same coders as a reply. send()
    // sends it; cancelling or dropping it sends nothing.
    static SwiftReplyEncoder* WTF_NONNULL createForMessage(Connection&, MessageName, uint64_t destinationID) SWIFT_RETURNS_RETAINED;

    // The encoder of a message that a recording keeps, which Swift encodes for a recorder in another process to record
    // again (appendSwiftEncodedRecordedMessage()). It is never sent.
    static SwiftReplyEncoder* WTF_NONNULL createForRecordedMessage(MessageName) SWIFT_RETURNS_RETAINED;

    // The encoder of a message with an asynchronous reply, whose reply ID is encoded first, as Connection::sendWithAsyncReply()
    // does. sendWithAsyncReply() sends it.
    static SwiftReplyEncoder* WTF_NONNULL createForAsyncMessage(Connection&, MessageName, uint64_t destinationID, bool replyCanDispatchOutOfOrder) SWIFT_RETURNS_RETAINED;

    // Sends the message of createForAsyncMessage() and returns whether it was sent. The completion handler is called once
    // either way, with a reply without a decoder if the reply was cancelled or invalid or the message was not sent.
    // Unsafe for Swift: its handler is made from a closure that need not be Sendable, and is called on another thread
    // (SwiftCoding.swift's sendWithAsyncReply(decodingReplyWith:completionHandler:) is the safe form).
    SWIFT_UNSAFE bool sendWithAsyncReply(SwiftAsyncReplyHandler&&);

    ~SwiftReplyEncoder()
    {
        if (m_encoder || m_inStream || m_asyncReply)
            cancel();
    }

    void encode(bool value) { encodeValue(value); }
    void encode(uint8_t value) { encodeValue(value); }
    void encode(uint16_t value) { encodeValue(value); }
    void encode(uint32_t value) { encodeValue(value); }
    void encode(uint64_t value) { encodeValue(value); }
    void encode(int8_t value) { encodeValue(value); }
    void encode(int16_t value) { encodeValue(value); }
    void encode(int32_t value) { encodeValue(value); }
    void encode(int64_t value) { encodeValue(value); }
    void encode(float value) { encodeValue(value); }
    void encode(double value) { encodeValue(value); }

    // Encodes bytes as the encoders of Vector<uint8_t> and std::span<const uint8_t> encode their contents.
    void encodeUInt8s(WTF::SpanUInt8 values NOESCAPE)
    {
        if (m_inStream) {
            streamEncoder().encodeSpan(values);
            return;
        }
        outOfStreamEncoder().encodeSpan(values);
    }

    // Encodes bytes as Encoder::encodeSpan encodes the elements of a span of a trivially copyable type of that alignment (1, 2,
    // 4 or 8), whose size is a multiple of it: the elements of such a span that Swift holds.
    void encodeBytes(WTF::SpanUInt8 bytes NOESCAPE, size_t alignment)
    {
        switch (alignment) {
        case 1:
            return encodeBytesAs<uint8_t>(bytes);
        case 2:
            return encodeBytesAs<uint16_t>(bytes);
        case 4:
            return encodeBytesAs<uint32_t>(bytes);
        case 8:
            return encodeBytesAs<uint64_t>(bytes);
        default:
            RELEASE_ASSERT_NOT_REACHED();
        }
    }

    // Encodes the characters of an ASCII string as String's encoder encodes an 8-bit string's.
    void encodeASCIICharacters(WTF::SpanUInt8 characters NOESCAPE)
    {
        ASSERT(charactersAreAllASCII(characters));
        if (m_inStream) {
            streamEncoder().encodeSpan(characters);
            return;
        }
        outOfStreamEncoder().encodeSpan(characters);
    }

    // Encodes a C++-decoded value with its own ArgumentCoder.
    void encodeSharedBuffer(const WebCore::SharedBuffer&);
    void encodeVideoInfo(const WebCore::VideoInfo&);
    void encodePathImpl(const WebCore::PathImpl&);
    void encodeImageBufferFormat(const WebCore::ImageBufferFormat&);
    void encodeImageBufferResourceLimits(const WebCore::ImageBufferResourceLimits&);
    void encodeClientOrigin(const WebCore::ClientOrigin&);
    void encodeDOMCacheIdentifier(const WebCore::DOMCacheIdentifier&);
    void encodeCacheInfos(const WebCore::DOMCacheEngine::CacheInfos&);
    void encodeString(const String&);
#if ENABLE(MEDIA_STREAM)
    void encodeCaptureConstraints(const WebCore::CaptureConstraints&);
#endif

#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT)
    // Encodes the WebCore::Path that decodeCGRendererPath() decoded into the CGPath and facts, with its own ArgumentCoder: the
    // segment of a path of one, or else the CGPath's elements, as C++ encodes a Path of a CGPath.
    void encodeCGRendererPath(CGPathRef _Nullable, CGRendererPathFacts);
    // Encodes the WebCore::PathSegment of the values that decodeCGRendererPathSegment() decoded, with its own ArgumentCoder.
    void encodeCGRendererPathSegment(CGRendererPathSegment);
#endif

#if OS(DARWIN)
    // Encodes a send right that the caller gives up, as C++ encodes a MachSendRight. Unsafe in Swift, which gives up
    // only the right of an IPCTypes.MachSendRight it consumes. A reply with attachments is never in the stream.
    SWIFT_UNSAFE void encodeSendRight(mach_port_t port)
    {
        auto sendRight = MachSendRight::adopt(port);
        RELEASE_ASSERT(!m_inStream);
        outOfStreamEncoder() << WTF::move(sendRight);
    }
#endif

    // Encodes a value with its own ArgumentCoder, for a reply that C++ encodes (CxxEncodedReply), which isn't in the
    // stream.
    template<typename T> void encodeWithArgumentCoder(T&& value) __attribute__((availability(swift, unavailable)))
    {
        RELEASE_ASSERT(!m_inStream);
        outOfStreamEncoder() << std::forward<T>(value);
    }

    // Returns false if the reply didn't fit in the stream buffer. It must then be encoded again, out of stream,
    // and sent again.
    bool send()
    {
        if (m_inStream) {
            m_inStream = false;
            bool fits = streamEncoder().isValid();
            m_streamEncoder.reset();
            if (fits)
                return true;
            continueOutOfStream();
            return false;
        }
        makeAsyncReplyEncoder();
        if (auto encoder = std::exchange(m_encoder, nullptr)) {
            if (!m_encodeDefaultReply) {
                RELEASE_ASSERT(m_connection);
                m_connection->sendMessage(makeUniqueRefFromNonNullUniquePtr(WTF::move(encoder)), { });
                return true;
            }
            sendOutOfStream(makeUniqueRefFromNonNullUniquePtr(WTF::move(encoder)));
        }
        return true;
    }

    void cancel()
    {
        if (m_inStream) {
            m_inStream = false;
            m_streamEncoder.reset();
            continueOutOfStream();
        }
        makeAsyncReplyEncoder();
        auto encoder = std::exchange(m_encoder, nullptr);
        // A message that Swift sends has no default to send instead.
        if (!encoder || !m_encodeDefaultReply)
            return;
        m_encodeDefaultReply(*encoder);
        sendOutOfStream(makeUniqueRefFromNonNullUniquePtr(WTF::move(encoder)));
    }

    // Gives back the unsent encoder of a message that failed to decode, so IPC replies as for any
    // unhandled message. Null for an asynchronous reply whose encoder was never made.
    std::unique_ptr<Encoder> discard()
    {
        m_asyncReply.reset();
        m_inStream = false;
        m_streamEncoder.reset();
        return std::exchange(m_encoder, nullptr);
    }

    // Called when the value that holds the reply to a main-thread handler's asynchronous message is destroyed: a reply
    // never sent is dropped, sending nothing, as a C++ handler's dropped CompletionHandler does.
    void endAsyncReply()
    {
        ASSERT_WITH_MESSAGE(!m_asyncReply && !m_encoder, "Completion handler should always be called");
        m_asyncReply.reset();
        m_encoder = nullptr;
    }

    // Called when the dispatch of a stream message ends: replies with the default reply if generated Swift
    // didn't reply, and makes later use crash, since the stream buffer is no longer the reply's.
    void endStreamDispatch()
    {
        cancel();
        m_streamConnection = nullptr;
    }

private:
    SwiftReplyEncoder(Connection& connection, UniqueRef<Encoder>&& encoder, DefaultReplyEncoder encodeDefaultReply)
        : m_connection(&connection)
        , m_encoder(encoder.moveToUniquePtr())
        , m_encodeDefaultReply(encodeDefaultReply)
    {
    }

    SwiftReplyEncoder(Connection& connection, UniqueRef<Encoder>&& encoder, Connection::AsyncReplyID replyID, bool replyCanDispatchOutOfOrder)
        : m_connection(&connection)
        , m_encoder(encoder.moveToUniquePtr())
        , m_encodeDefaultReply(nullptr)
        , m_asyncMessageReplyID(replyID)
        , m_replyCanDispatchOutOfOrder(replyCanDispatchOutOfOrder)
    {
    }

    SwiftReplyEncoder(Connection& connection, MessageName replyName, uint64_t replyID, DefaultReplyEncoder encodeDefaultReply)
        : m_connection(&connection)
        , m_encodeDefaultReply(encodeDefaultReply)
        , m_asyncReply(AsyncReply { replyName, replyID })
    {
    }

    explicit SwiftReplyEncoder(UniqueRef<Encoder>&& encoder)
        : m_encoder(encoder.moveToUniquePtr())
        , m_encodeDefaultReply(nullptr)
    {
    }

    SwiftReplyEncoder(StreamServerConnection& connection, Connection::SyncRequestID syncRequestID, bool isReplyStreamEncodable, DefaultReplyEncoder encodeDefaultReply)
        : m_connection(&connection.connection())
        , m_encodeDefaultReply(encodeDefaultReply)
        , m_streamConnection(&connection)
        , m_syncRequestID(syncRequestID)
        , m_inStream(isReplyStreamEncodable && connection.m_isProcessingStreamMessage)
    {
        if (!m_inStream)
            m_encoder = makeUnique<Encoder>(MessageName::SyncMessageReply, syncRequestID.toUInt64());
    }

    void makeAsyncReplyEncoder()
    {
        if (auto reply = std::exchange(m_asyncReply, std::nullopt))
            m_encoder = makeUnique<Encoder>(reply->name, reply->destinationID);
    }

    Encoder& outOfStreamEncoder()
    {
        makeAsyncReplyEncoder();
        RELEASE_ASSERT(m_encoder);
        return *m_encoder;
    }

    template<typename Unit> void encodeBytesAs(std::span<const uint8_t> bytes)
    {
        RELEASE_ASSERT(!(bytes.size() % sizeof(Unit)) && !(reinterpret_cast<uintptr_t>(bytes.data()) % alignof(Unit)));
        auto units = spanReinterpretCast<const Unit>(bytes);
        if (m_inStream) {
            streamEncoder().encodeSpan(units);
            return;
        }
        outOfStreamEncoder().encodeSpan(units);
    }

    template<typename T> void encodeValue(T value)
    {
        if (m_inStream) {
            streamEncoder() << value;
            return;
        }
        outOfStreamEncoder() << value;
    }

    // The stream buffer is only acquired when the reply is first encoded, after its message is decoded.
    StreamConnectionEncoder& streamEncoder()
    {
        RELEASE_ASSERT(m_streamConnection);
        if (!m_streamEncoder) {
            m_streamSpan = m_streamConnection->m_buffer.acquireAll();
            m_streamEncoder.emplace(MessageName::SyncMessageReply, m_streamSpan);
        }
        return *m_streamEncoder;
    }

    // Tells the client in the stream that the reply comes out of stream, as sendSyncReply() does.
    void continueOutOfStream()
    {
        RELEASE_ASSERT(m_streamConnection);
        if (m_streamSpan.empty())
            m_streamSpan = m_streamConnection->m_buffer.acquireAll();
        StreamConnectionEncoder { MessageName::ProcessOutOfStreamMessage, m_streamSpan };
        m_encoder = makeUnique<Encoder>(MessageName::SyncMessageReply, m_syncRequestID->toUInt64());
    }

    void sendOutOfStream(UniqueRef<Encoder>&& encoder)
    {
        RELEASE_ASSERT(m_connection);
        if (!m_streamConnection) {
            m_connection->sendSyncReply(WTF::move(encoder));
            return;
        }
        // As sendSyncReply(), a reply to a message in the stream is sent after the stream buffer is released.
        if (m_streamConnection->m_isProcessingStreamMessage) {
            m_streamConnection->m_syncReplyToDispatch = encoder.moveToUniquePtr();
            return;
        }
        m_connection->sendSyncReply(WTF::move(encoder));
    }

    // Null only for a recorded message's encoder, which is never sent.
    const RefPtr<Connection> m_connection;
    std::unique_ptr<Encoder> m_encoder;
    DefaultReplyEncoder m_encodeDefaultReply;
    RefPtr<StreamServerConnection> m_streamConnection;
    std::optional<Connection::SyncRequestID> m_syncRequestID;
    std::span<uint8_t> m_streamSpan;
    std::optional<StreamConnectionEncoder> m_streamEncoder;
    // The reply of createForAsyncReply() until its encoder is made.
    struct AsyncReply {
        MessageName name;
        uint64_t destinationID;
    };
    std::optional<AsyncReply> m_asyncReply;
    Markable<Connection::AsyncReplyID> m_asyncMessageReplyID;
    bool m_replyCanDispatchOutOfOrder { false };
    bool m_inStream { false };
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

// The 8-bit WTF::String that C++ decoding gives for ASCII characters.
inline String stringForASCIICharacters(WTF::SpanUInt8 characters NOESCAPE)
{
    ASSERT(charactersAreAllASCII(characters));
    if (characters.empty())
        return emptyString();
    return String { byteCast<Latin1Character>(characters) };
}

// Writes the UTF-8 form of an 8-bit WTF::String to utf8, which must have room for twice its length. Returns the
// length written.
inline size_t writeUTF8ForLatin1String(const String& string, WTF::MutableSpanUInt8 utf8 NOESCAPE)
{
    RELEASE_ASSERT(string.is8Bit());
    return writeUTF8ForLatin1Characters(string.span8(), utf8);
}

// Keeps the messages for a receiver written in Swift coming from the stream connection, as
// ScopedActiveMessageReceiveQueue does for a C++ receiver, until it goes.
class SwiftStreamReceiverRegistration final : public RefCounted<SwiftStreamReceiverRegistration> {
public:
    static Ref<SwiftStreamReceiverRegistration> create(StreamServerConnection& streamConnection, StreamMessageReceiver& receiver, ReceiverName receiverName, uint64_t identifier)
    {
        return adoptRef(*new SwiftStreamReceiverRegistration(streamConnection, receiver, receiverName, identifier));
    }

    ~SwiftStreamReceiverRegistration()
    {
        m_streamConnection->stopReceivingMessages(m_receiverName, m_identifier);
    }

private:
    SwiftStreamReceiverRegistration(StreamServerConnection& streamConnection, StreamMessageReceiver& receiver, ReceiverName receiverName, uint64_t identifier)
        : m_streamConnection(streamConnection)
        , m_receiverName(receiverName)
        , m_identifier(identifier)
    {
        streamConnection.startReceivingMessages(receiver, receiverName, identifier);
    }

    const Ref<StreamServerConnection> m_streamConnection;
    const ReceiverName m_receiverName;
    const uint64_t m_identifier;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

template<typename> struct IsRefOfStreamMessageReceiver : std::false_type { };
template<typename T> struct IsRefOfStreamMessageReceiver<Ref<T>> : std::bool_constant<std::derived_from<T, StreamMessageReceiver>> { };

// An owner whose shared preferences never change says so with a static constexpr hasFixedSharedPreferencesForWebProcess.
template<typename Owner>
concept HasFixedSharedPreferencesForWebProcess = Owner::hasFixedSharedPreferencesForWebProcess;

// Registers a Swift receiver's message forwarder for those messages on the stream connection of the receiver that owns
// it, whose shared preferences the forwarder then reads, through a weak pointer, or keeps a copy of if they never change.
// Null if the owner's stream connection has gone. For Swift, which passes the owner, a foreign reference type, as a pointer to it, and which can't pass a
// forwarder as the StreamMessageReceiver it is, but can pass the Ref to it that it holds. The static_asserts are there
// because the constraints aren't enforced for Swift callers.
template<typename OwnerPointer, typename ForwarderRef>
SwiftStreamReceiverRegistration* WTF_NULLABLE registerSwiftStreamReceiver(const OwnerPointer& ownerPointer, const ForwarderRef& forwarder, ReceiverName receiverName, uint64_t identifier) SWIFT_RETURNS_RETAINED {
    static_assert(std::is_pointer_v<OwnerPointer>);
    static_assert(IsRefOfStreamMessageReceiver<ForwarderRef>::value);
    auto& owner = *ownerPointer;
    // An owner whose stream connection goes on its work queue is only read there.
    if constexpr (requires { owner.isWorkQueueCurrent(); })
        RELEASE_ASSERT(owner.isWorkQueueCurrent());
    RefPtr streamConnection = owner.streamConnection();
    if (!streamConnection)
        return nullptr;
    using SharedPreferences = decltype(owner.sharedPreferencesForWebProcess());
    if constexpr (HasFixedSharedPreferencesForWebProcess<std::remove_cvref_t<decltype(owner)>>) {
        forwarder->setSharedPreferencesProvider([sharedPreferences = owner.sharedPreferencesForWebProcess()]() -> SharedPreferences {
            return sharedPreferences;
        });
    } else {
        forwarder->setSharedPreferencesProvider([weakOwner = WeakPtr { owner }] -> SharedPreferences {
            if (RefPtr protectedOwner = weakOwner.get())
                return protectedOwner->sharedPreferencesForWebProcess();
            return std::nullopt;
        });
    }
    return &SwiftStreamReceiverRegistration::create(*streamConnection, forwarder.get(), receiverName, identifier).leakRef();
}

// Keeps the Swift object to which a 'SwiftImplementation' receiver with 'SwiftState=' dispatches the messages that go to
// its Swift state. Only the receiver's generated message receiver, which includes the Swift-generated header, names its
// class, as which it sets and gets it.
class SwiftStateDispatch {
    WTF_MAKE_NONCOPYABLE(SwiftStateDispatch);
public:
    SwiftStateDispatch() = default;

    ~SwiftStateDispatch()
    {
        if (m_dispatch)
            m_destroy(m_dispatch);
    }

    explicit operator bool() const { return m_dispatch; }

    template<typename Dispatch> SWIFT_UNSAFE void set(Dispatch dispatch)
    {
        RELEASE_ASSERT(!m_dispatch);
        m_dispatch = makeUniqueWithoutFastMallocCheck<Dispatch>(WTF::move(dispatch)).release();
        m_destroy = [](void* dispatch) {
            delete static_cast<Dispatch*>(dispatch);
        };
    }

    template<typename Dispatch> SWIFT_UNSAFE Dispatch& get() const { return *static_cast<Dispatch*>(m_dispatch); }

private:
    void* m_dispatch { nullptr };
    void (*m_destroy)(void*) { nullptr };
};

// Builds the WTF::String that generated Swift hands to C++ for a Swift String, one code unit at a time
// as SwiftReplyEncoder encodes one.
class SwiftStringBuilder {
public:
    void appendLatin1(uint8_t character) { m_builder.append(Latin1Character { character }); }
    void appendUTF16(uint16_t codeUnit) { m_builder.append(static_cast<char16_t>(codeUnit)); }
    String toString() { return m_builder.toString(); }

private:
    StringBuilder m_builder;
} SWIFT_SELF_CONTAINED;

#if USE(CG)
// Encodes a CGColorSpace as C++ encodes a WebCore::ColorSpace of it, for a reply that C++ encodes (CxxEncodedReply).
void encodeColorSpace(SwiftReplyEncoder&, CGColorSpaceRef WTF_NONNULL);
#endif

} // namespace IPC
