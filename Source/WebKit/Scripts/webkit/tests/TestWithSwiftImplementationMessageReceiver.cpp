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

#include "config.h"
#include "TestWithSwiftImplementation.h"

#include "ArgumentCoders.h" // NOLINT
#include "Decoder.h" // NOLINT
#include "HandleMessage.h" // NOLINT
#if PLATFORM(COCOA)
#include "NoSwiftForm.h" // NOLINT
#endif
#include "TestWithSwiftImplementationMessages.h" // NOLINT
#if PLATFORM(COCOA)
#include <WebCore/ProcessIdentifier.h> // NOLINT
#endif
#include <WebCore/RegistrableDomain.h> // NOLINT
#if PLATFORM(COCOA)
#include <WebCore/ResourceRequest.h> // NOLINT
#endif
#include <wtf/HashSet.h> // NOLINT
#include <wtf/URLHash.h> // NOLINT
#if PLATFORM(COCOA)
#include <wtf/Variant.h> // NOLINT
#endif
#include <wtf/text/WTFString.h> // NOLINT

#if ENABLE(IPC_TESTING_API)
#include "JSIPCBinding.h"
#endif

namespace WebKit {

void TestWithSwiftImplementation::didReceiveMessage(IPC::Connection& connection, IPC::Decoder& decoder)
{
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::SendString::name()) {
        IPC::handleSwiftMessage<Messages::TestWithSwiftImplementation::SendString>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchSendString);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::SendStringAsync::name()) {
        IPC::handleSwiftMessageAsync<Messages::TestWithSwiftImplementation::SendStringAsync>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchSendStringAsync);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::SendDirect::name()) {
        IPC::handleSwiftMessage<Messages::TestWithSwiftImplementation::SendDirect>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchSendDirect);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::AsyncReplyValue::name()) {
        IPC::handleSwiftMessageAsync<Messages::TestWithSwiftImplementation::AsyncReplyValue>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchAsyncReplyValue);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::AsyncEmptyReplyValue::name()) {
        IPC::handleSwiftMessageAsync<Messages::TestWithSwiftImplementation::AsyncEmptyReplyValue>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchAsyncEmptyReplyValue);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::SetDomains::name()) {
        IPC::handleSwiftMessageAsync<Messages::TestWithSwiftImplementation::SetDomains>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchSetDomains);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::SendCxxString::name()) {
        IPC::handleMessage<Messages::TestWithSwiftImplementation::SendCxxString>(connection, decoder, this, &TestWithSwiftImplementation::sendCxxString);
        return;
    }
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::TakeCxxDecodedURL::name()) {
        IPC::handleSwiftMessage<Messages::TestWithSwiftImplementation::TakeCxxDecodedURL>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchTakeCxxDecodedURL);
        return;
    }
#if PLATFORM(COCOA)
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::TakeCxxDecodedOnCocoa::name()) {
        IPC::handleSwiftMessageAsync<Messages::TestWithSwiftImplementation::TakeCxxDecodedOnCocoa>(connection, decoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchTakeCxxDecodedOnCocoa);
        return;
    }
#endif
#if PLATFORM(COCOA)
#endif
    UNUSED_PARAM(connection);
    RELEASE_LOG_ERROR(IPC, "Unhandled message %s to %" PRIu64, IPC::description(decoder.messageName()).characters(), decoder.destinationID());
    decoder.markInvalid();
}

void TestWithSwiftImplementation::didReceiveSyncMessage(IPC::Connection& connection, IPC::Decoder& decoder, UniqueRef<IPC::Encoder>& replyEncoder)
{
    if (decoder.messageName() == Messages::TestWithSwiftImplementation::SendStringSync::name()) {
        IPC::handleSwiftMessageSynchronous<Messages::TestWithSwiftImplementation::SendStringSync>(connection, decoder, replyEncoder, this, &SwiftDispatch::TestWithSwiftImplementation::dispatchSendStringSync);
        return;
    }
    UNUSED_PARAM(connection);
    UNUSED_PARAM(replyEncoder);
    RELEASE_LOG_ERROR(IPC, "Unhandled synchronous message %s to %" PRIu64, description(decoder.messageName()).characters(), decoder.destinationID());
    decoder.markInvalid();
}

} // namespace WebKit

namespace IPC {

URL takeDecoded(CxxDecodedArgument<URL>& argument)
{
    auto value = argument.take();
    RELEASE_ASSERT(value);
    return WTF::move(*value);
}
#if PLATFORM(COCOA)
WebCore::ResourceRequest takeDecoded(CxxDecodedArgument<WebCore::ResourceRequest>& argument)
{
    auto value = argument.take();
    RELEASE_ASSERT(value);
    return WTF::move(*value);
}
#endif

} // namespace IPC

namespace CxxEncodedReplies {
namespace TestWithSwiftImplementation {

#if PLATFORM(COCOA)
void encodeTakeCxxDecodedOnCocoaReply(IPC::SwiftReplyEncoder& encoder, const Variant<WebKit::NoSwiftForm, WebCore::ProcessIdentifier>& reply)
{
    encoder.encodeWithArgumentCoder(reply);
}
#endif

} // namespace TestWithSwiftImplementation
} // namespace CxxEncodedReplies

#if ENABLE(IPC_TESTING_API)

namespace IPC {

template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SendString>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendString::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SendStringAsync>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendStringAsync::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::TestWithSwiftImplementation_SendStringAsync>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendStringAsync::ReplyArguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SendStringSync>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendStringSync::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::TestWithSwiftImplementation_SendStringSync>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendStringSync::ReplyArguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SendDirect>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendDirect::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_AsyncReplyValue>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::AsyncReplyValue::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::TestWithSwiftImplementation_AsyncReplyValue>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::AsyncReplyValue::ReplyArguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_AsyncEmptyReplyValue>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::AsyncEmptyReplyValue::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::TestWithSwiftImplementation_AsyncEmptyReplyValue>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::AsyncEmptyReplyValue::ReplyArguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SetDomains>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SetDomains::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::TestWithSwiftImplementation_SetDomains>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SetDomains::ReplyArguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SendCxxString>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendCxxString::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_TakeCxxDecodedURL>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::TakeCxxDecodedURL::Arguments>(globalObject, decoder);
}
#if PLATFORM(COCOA)
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_TakeCxxDecodedOnCocoa>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::TakeCxxDecodedOnCocoa::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::TestWithSwiftImplementation_TakeCxxDecodedOnCocoa>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::TakeCxxDecodedOnCocoa::ReplyArguments>(globalObject, decoder);
}
#endif
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SendStringAsyncReply>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SendStringAsyncReply::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_AsyncReplyValueReply>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::AsyncReplyValueReply::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_AsyncEmptyReplyValueReply>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::AsyncEmptyReplyValueReply::Arguments>(globalObject, decoder);
}
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_SetDomainsReply>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::SetDomainsReply::Arguments>(globalObject, decoder);
}
#if PLATFORM(COCOA)
template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::TestWithSwiftImplementation_TakeCxxDecodedOnCocoaReply>(JSC::JSGlobalObject* globalObject, Decoder& decoder)
{
    return jsValueForDecodedArguments<Messages::TestWithSwiftImplementation::TakeCxxDecodedOnCocoaReply::Arguments>(globalObject, decoder);
}
#endif

}

#endif

