/*
 * Copyright (C) 2021-2023 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1.  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 * 2.  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include "ArgumentCoders.h"
#include "Connection.h"
#include "MessageNames.h"
#include "SwiftCoding.h"
#include <WebCore/ProcessIdentifier.h>
#include <wtf/Forward.h>
#include <wtf/HashSet.h>
#include <wtf/RuntimeApplicationChecks.h>
#include <wtf/ThreadSafeRefCounted.h>
#include <wtf/Variant.h>
#include <wtf/text/WTFString.h>

namespace WebCore {
class ResourceRequest;
}

namespace Messages {
namespace TestWithSwiftImplementation {

static inline IPC::ReceiverName messageReceiverName()
{
    return IPC::ReceiverName::TestWithSwiftImplementation;
}

class SendString {
public:
    using Arguments = std::tuple<String>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SendString; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit SendString(const String& url)
        : m_url(url)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_url;
    }

private:
    const String& m_url;
};

class SendStringAsync {
public:
    using Arguments = std::tuple<String>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SendStringAsync; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    static IPC::MessageName asyncMessageReplyName() { return IPC::MessageName::TestWithSwiftImplementation_SendStringAsyncReply; }
    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;
    using ReplyArguments = std::tuple<String>;
    using Reply = CompletionHandler<void(String&&)>;
    using Promise = WTF::NativePromise<String, IPC::Error>;
    explicit SendStringAsync(const String& url)
        : m_url(url)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_url;
    }

private:
    const String& m_url;
};

class SendStringSync {
public:
    using Arguments = std::tuple<String>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SendStringSync; }
    static constexpr bool isSync = true;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;
    using ReplyArguments = std::tuple<uint64_t>;
    using Reply = CompletionHandler<void(uint64_t)>;
    explicit SendStringSync(const String& url)
        : m_url(url)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_url;
    }

private:
    const String& m_url;
};

class SendDirect {
public:
    using Arguments = std::tuple<uint32_t>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SendDirect; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit SendDirect(uint32_t value)
        : m_value(value)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_value;
    }

private:
    uint32_t m_value;
};

class AsyncReplyValue {
public:
    using Arguments = std::tuple<uint32_t>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_AsyncReplyValue; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    static IPC::MessageName asyncMessageReplyName() { return IPC::MessageName::TestWithSwiftImplementation_AsyncReplyValueReply; }
    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;
    using ReplyArguments = std::tuple<bool>;
    using Reply = CompletionHandler<void(bool)>;
    using Promise = WTF::NativePromise<bool, IPC::Error>;
    explicit AsyncReplyValue(uint32_t value)
        : m_value(value)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_value;
    }

private:
    uint32_t m_value;
};

class AsyncEmptyReplyValue {
public:
    using Arguments = std::tuple<uint32_t>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_AsyncEmptyReplyValue; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    static IPC::MessageName asyncMessageReplyName() { return IPC::MessageName::TestWithSwiftImplementation_AsyncEmptyReplyValueReply; }
    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;
    using ReplyArguments = std::tuple<>;
    using Reply = CompletionHandler<void()>;
    using Promise = WTF::NativePromise<void, IPC::Error>;
    explicit AsyncEmptyReplyValue(uint32_t value)
        : m_value(value)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_value;
    }

private:
    uint32_t m_value;
};

class SetDomains {
public:
    using Arguments = std::tuple<HashSet<WebCore::RegistrableDomain>>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SetDomains; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    static IPC::MessageName asyncMessageReplyName() { return IPC::MessageName::TestWithSwiftImplementation_SetDomainsReply; }
    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;
    using ReplyArguments = std::tuple<>;
    using Reply = CompletionHandler<void()>;
    using Promise = WTF::NativePromise<void, IPC::Error>;
    explicit SetDomains(const HashSet<WebCore::RegistrableDomain>& domains)
        : m_domains(domains)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        SUPPRESS_FORWARD_DECL_ARG encoder << m_domains;
    }

private:
    SUPPRESS_FORWARD_DECL_MEMBER const HashSet<WebCore::RegistrableDomain>& m_domains;
};

class SendCxxString {
public:
    using Arguments = std::tuple<String>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SendCxxString; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit SendCxxString(const String& url)
        : m_url(url)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_url;
    }

private:
    const String& m_url;
};

class TakeCxxDecodedURL {
public:
    using Arguments = std::tuple<URL>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_TakeCxxDecodedURL; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit TakeCxxDecodedURL(const URL& url)
        : m_url(url)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        SUPPRESS_FORWARD_DECL_ARG encoder << m_url;
    }

private:
    SUPPRESS_FORWARD_DECL_MEMBER const URL& m_url;
};

#if PLATFORM(COCOA)
class TakeCxxDecodedOnCocoa {
public:
    using Arguments = std::tuple<WebCore::ResourceRequest, URL>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_TakeCxxDecodedOnCocoa; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    static IPC::MessageName asyncMessageReplyName() { return IPC::MessageName::TestWithSwiftImplementation_TakeCxxDecodedOnCocoaReply; }
    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;
    using ReplyArguments = std::tuple<Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>>;
    using Reply = CompletionHandler<void(Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>&&)>;
    using Promise = WTF::NativePromise<Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>, IPC::Error>;
    TakeCxxDecodedOnCocoa(const WebCore::ResourceRequest& resourceRequest, const URL& url)
        : m_resourceRequest(resourceRequest)
        , m_url(url)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        SUPPRESS_FORWARD_DECL_ARG encoder << m_resourceRequest;
        SUPPRESS_FORWARD_DECL_ARG encoder << m_url;
    }

private:
    SUPPRESS_FORWARD_DECL_MEMBER const WebCore::ResourceRequest& m_resourceRequest;
    SUPPRESS_FORWARD_DECL_MEMBER const URL& m_url;
};
#endif

class SendStringAsyncReply {
public:
    using Arguments = std::tuple<String>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SendStringAsyncReply; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit SendStringAsyncReply(const String& reply)
        : m_reply(reply)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_reply;
    }

private:
    const String& m_reply;
};

class AsyncReplyValueReply {
public:
    using Arguments = std::tuple<bool>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_AsyncReplyValueReply; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit AsyncReplyValueReply(bool reply)
        : m_reply(reply)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        encoder << m_reply;
    }

private:
    bool m_reply;
};

class AsyncEmptyReplyValueReply {
public:
    using Arguments = std::tuple<>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_AsyncEmptyReplyValueReply; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    AsyncEmptyReplyValueReply()
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
    }

private:
};

class SetDomainsReply {
public:
    using Arguments = std::tuple<>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_SetDomainsReply; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    SetDomainsReply()
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
    }

private:
};

#if PLATFORM(COCOA)
class TakeCxxDecodedOnCocoaReply {
public:
    using Arguments = std::tuple<Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>>;

    static constexpr IPC::MessageName name() { return IPC::MessageName::TestWithSwiftImplementation_TakeCxxDecodedOnCocoaReply; }
    static constexpr bool isSync = false;
    static constexpr bool canDispatchOutOfOrder = false;
    static constexpr bool replyCanDispatchOutOfOrder = false;
    static constexpr bool deferSendingIfSuspended = false;

    explicit TakeCxxDecodedOnCocoaReply(const Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>& result)
        : m_result(result)
    {
    }

    template<typename Encoder>
    void encode(Encoder& encoder)
    {
        SUPPRESS_FORWARD_DECL_ARG encoder << m_result;
    }

private:
    SUPPRESS_FORWARD_DECL_MEMBER const Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>& m_result;
};
#endif

} // namespace TestWithSwiftImplementation
} // namespace Messages
namespace CxxDecodedArguments {
namespace TestWithSwiftImplementation {

using TakeCxxDecodedURLUrl = IPC::CxxDecodedArgument<URL>;
#if PLATFORM(COCOA)
using TakeCxxDecodedOnCocoaResourceRequest = IPC::CxxDecodedArgument<WebCore::ResourceRequest>;
#endif
#if PLATFORM(COCOA)
using TakeCxxDecodedOnCocoaUrl = IPC::CxxDecodedArgument<URL>;
#endif

} // namespace TestWithSwiftImplementation
} // namespace CxxDecodedArguments

namespace IPC {

URL takeDecoded(CxxDecodedArgument<URL>&);
#if PLATFORM(COCOA)
WebCore::ResourceRequest takeDecoded(CxxDecodedArgument<WebCore::ResourceRequest>&);
#endif

} // namespace IPC

namespace CxxEncodedReplies {
namespace TestWithSwiftImplementation {

#if PLATFORM(COCOA)
void encodeTakeCxxDecodedOnCocoaReply(IPC::SwiftReplyEncoder&, const Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>&);
#endif

} // namespace TestWithSwiftImplementation
} // namespace CxxEncodedReplies

namespace WebKit {
class TestWithSwiftImplementation;
}

// What TestWithSwiftImplementationMessageReceiver.swift implements, with @cxx @implementation: the dispatch of each message that
// takes Swift types, which decodes it and calls the handler, and returns false if it is malformed.
namespace SwiftDispatch {
namespace TestWithSwiftImplementation {

bool dispatchSendString(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder);
bool dispatchSendStringAsync(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder, IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply);
bool dispatchSendStringSync(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder, IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply);
bool dispatchSendDirect(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder);
bool dispatchAsyncReplyValue(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder, IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply);
bool dispatchAsyncEmptyReplyValue(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder, IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply);
bool dispatchSetDomains(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder, IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply);
bool dispatchTakeCxxDecodedURL(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder);
bool dispatchTakeCxxDecodedOnCocoa(WebKit::TestWithSwiftImplementation* WTF_NONNULL target, IPC::Connection* WTF_NONNULL receivingConnection, IPC::SwiftDecoder, IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply);

} // namespace TestWithSwiftImplementation
} // namespace SwiftDispatch

