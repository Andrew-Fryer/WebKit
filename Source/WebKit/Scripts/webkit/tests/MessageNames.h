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

#include <algorithm>
#include <array>
#include <type_traits>
#include <wtf/EnumTraits.h>
#include <wtf/text/ASCIILiteral.h>

namespace IPC {

enum class ProcessName : uint8_t {
    UI,
    Networking,
    GPU,
    WebContent,
    Model,
    Unknown
};

enum class ReceiverName : uint8_t {
    TestWithCVPixelBuffer = 1
    , TestWithDeferSendingOption = 2
    , TestWithDescribeArgumentsOnEveryPort = 3
    , TestWithDispatchedFromAndTo = 4
    , TestWithEnabledBy = 5
    , TestWithEnabledByAndConjunction = 6
    , TestWithEnabledByOrConjunction = 7
    , TestWithIfMessage = 8
    , TestWithImageData = 9
    , TestWithLegacyReceiver = 10
    , TestWithMultiLineExtendedAttributes = 11
    , TestWithMultipleDispatchedFrom = 12
    , TestWithSemaphore = 13
    , TestWithSpanOfConst = 14
    , TestWithStream = 15
    , TestWithStreamBatched = 16
    , TestWithStreamBuffer = 17
    , TestWithStreamServerConnectionHandle = 18
    , TestWithStreamSwift = 19
    , TestWithStreamSwiftEnabledBy = 20
    , TestWithStreamSwiftImplementation = 21
    , TestWithStreamSwiftLentState = 22
    , TestWithStreamSwiftRecordable = 23
    , TestWithStreamSwiftReplyValues = 24
    , TestWithStreamSwiftState = 25
    , TestWithStreamSwiftTypes = 26
    , TestWithSuperclass = 27
    , TestWithSuperclassAndWantsAsyncDispatch = 28
    , TestWithSuperclassAndWantsDispatch = 29
    , TestWithSwift = 30
    , TestWithSwiftConditionally = 31
    , TestWithSwiftConditionallyAndEnabledBy = 32
    , TestWithSwiftImplementation = 33
    , TestWithSwiftImplementationAndSuperclass = 34
    , TestWithSwiftImplementationAndWantsDispatch = 35
    , TestWithSwiftTarget = 36
    , TestWithSwiftTypes = 37
    , TestWithSwiftTypesOptIn = 38
    , TestWithSwiftUntrusted = 39
    , TestWithSwiftWorkQueue = 40
    , TestWithValidator = 41
    , TestWithWantsAsyncDispatch = 42
    , TestWithWantsDispatch = 43
    , TestWithWantsDispatchNoSyncMessages = 44
    , TestWithWorkQueueSwiftImplementation = 45
    , TestWithWorkQueueSwiftState = 46
    , TestWithoutAttributes = 47
    , TestWithoutUsingIPCConnection = 48
    , IPC = 49
    , Invalid = 50
};

enum class MessageName : uint16_t {
#if USE(AVFOUNDATION)
    TestWithCVPixelBuffer_ReceiveCVPixelBufferReply,
    TestWithCVPixelBuffer_SendCVPixelBuffer,
#endif
    TestWithDeferSendingOption_MultipleIndices,
    TestWithDeferSendingOption_NoIndices,
    TestWithDeferSendingOption_NoOptions,
    TestWithDeferSendingOption_OneIndex,
    TestWithDescribeArgumentsOnEveryPort_TestMessage,
    TestWithDispatchedFromAndTo_AlwaysEnabled,
    TestWithDispatchedFromAndTo_UntrustedOrigin,
    TestWithEnabledByAndConjunction_AlwaysEnabled,
    TestWithEnabledByOrConjunction_AlwaysEnabled,
    TestWithEnabledBy_AlwaysEnabled,
    TestWithEnabledBy_ConditionallyEnabled,
    TestWithEnabledBy_ConditionallyEnabledAnd,
    TestWithEnabledBy_ConditionallyEnabledOr,
#if PLATFORM(COCOA) || PLATFORM(GTK)
    TestWithIfMessage_LoadURL,
#endif
    TestWithImageData_ReceiveImageDataReply,
    TestWithImageData_SendBitmapOrText,
    TestWithImageData_SendImageData,
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION && SOME_OTHER_MESSAGE_CONDITION))
    TestWithLegacyReceiver_AddEvent,
#endif
    TestWithLegacyReceiver_Close,
    TestWithLegacyReceiver_CreatePluginReply,
#if ENABLE(DEPRECATED_FEATURE)
    TestWithLegacyReceiver_DeprecatedOperation,
#endif
#if PLATFORM(MAC)
    TestWithLegacyReceiver_DidCreateWebProcessConnection,
#endif
    TestWithLegacyReceiver_DidReceivePolicyDecision,
#if ENABLE(FEATURE_FOR_TESTING)
    TestWithLegacyReceiver_ExperimentalOperation,
#endif
    TestWithLegacyReceiver_GetPluginsReply,
#if PLATFORM(MAC)
    TestWithLegacyReceiver_InterpretKeyEventReply,
#endif
#if ENABLE(TOUCH_EVENTS)
    TestWithLegacyReceiver_LoadSomething,
    TestWithLegacyReceiver_LoadSomethingElse,
#endif
    TestWithLegacyReceiver_LoadURL,
    TestWithLegacyReceiver_OpaqueTypeSecurityAssertionReply,
    TestWithLegacyReceiver_PreferencesDidChange,
    TestWithLegacyReceiver_RunJavaScriptAlertReply,
    TestWithLegacyReceiver_SendDoubleAndFloat,
    TestWithLegacyReceiver_SendInts,
    TestWithLegacyReceiver_SetVideoLayerID,
    TestWithLegacyReceiver_TemplateTest,
    TestWithLegacyReceiver_TestParameterAttributes,
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION || SOME_OTHER_MESSAGE_CONDITION))
    TestWithLegacyReceiver_TouchEvent,
#endif
    TestWithMultiLineExtendedAttributes_AlwaysEnabled,
    TestWithMultipleDispatchedFrom_AlwaysEnabled,
    TestWithSemaphore_ReceiveSemaphoreReply,
    TestWithSemaphore_SendSemaphore,
    TestWithSpanOfConst_TestSpanOfConstFloat,
    TestWithSpanOfConst_TestSpanOfConstFloatSegments,
    TestWithStreamBatched_SendString,
    TestWithStreamBuffer_SendStreamBuffer,
    TestWithStreamServerConnectionHandle_SendStreamServerConnection,
    TestWithStreamSwiftEnabledBy_SendString,
#if PLATFORM(COCOA)
    TestWithStreamSwiftImplementation_SendCocoaValue,
#endif
    TestWithStreamSwiftImplementation_SendCxxDecodedReply,
    TestWithStreamSwiftImplementation_SendCxxString,
    TestWithStreamSwiftImplementation_SendCxxStringAsyncReply,
    TestWithStreamSwiftImplementation_SendEmpty,
    TestWithStreamSwiftImplementation_SendLentBytes,
    TestWithStreamSwiftImplementation_SendSendRight,
    TestWithStreamSwiftImplementation_SendString,
    TestWithStreamSwiftImplementation_SendStringAsyncReply,
    TestWithStreamSwiftImplementation_SendValues,
    TestWithStreamSwiftImplementation_SendWithConnection,
    TestWithStreamSwiftLentState_Draw,
    TestWithStreamSwiftLentState_FillPath,
    TestWithStreamSwiftLentState_Reset,
    TestWithStreamSwiftLentState_SetLabel,
    TestWithStreamSwiftLentState_SetSemaphore,
    TestWithStreamSwiftLentState_SetValues,
#if PLATFORM(COCOA)
    TestWithStreamSwiftRecordable_Draw,
#endif
    TestWithStreamSwiftRecordable_DrawGlyphs,
    TestWithStreamSwiftRecordable_DrawRun,
    TestWithStreamSwiftRecordable_FillPath,
    TestWithStreamSwiftRecordable_Reset,
    TestWithStreamSwiftRecordable_SetLabel,
    TestWithStreamSwiftRecordable_SetLabelSource,
    TestWithStreamSwiftRecordable_SetMatrix,
    TestWithStreamSwiftRecordable_SetSemaphore,
    TestWithStreamSwiftRecordable_SetSource,
    TestWithStreamSwiftRecordable_SetValues,
    TestWithStreamSwiftState_SendCxxString,
    TestWithStreamSwiftState_SendStringAsyncReply,
    TestWithStreamSwiftState_SendToReceiver,
    TestWithStreamSwiftState_SendValues,
    TestWithStreamSwiftState_SendWithConnection,
    TestWithStreamSwiftTypes_SendCxxDecodedReply,
    TestWithStreamSwiftTypes_SendCxxString,
    TestWithStreamSwiftTypes_SendEmptyAsyncReply,
    TestWithStreamSwiftTypes_SendLentBytes,
    TestWithStreamSwiftTypes_SendSemaphore,
    TestWithStreamSwiftTypes_SendString,
    TestWithStreamSwiftTypes_SendStringAsyncReply,
    TestWithStreamSwiftTypes_SendValues,
    TestWithStreamSwiftTypes_SendValuesAsyncReply,
    TestWithStreamSwift_SendLentView,
    TestWithStreamSwift_SendString,
    TestWithStream_CallWithIdentifierReply,
#if PLATFORM(COCOA)
    TestWithStream_SendMachSendRight,
#endif
    TestWithStream_SendString,
    TestWithStream_SendStringAsyncReply,
    TestWithSuperclassAndWantsAsyncDispatch_LoadURL,
    TestWithSuperclassAndWantsDispatch_LoadURL,
    TestWithSuperclass_LoadURL,
#if ENABLE(TEST_FEATURE)
    TestWithSuperclass_TestAsyncMessageAnyThreadReply,
    TestWithSuperclass_TestAsyncMessageReply,
    TestWithSuperclass_TestAsyncMessageWithConnectionReply,
    TestWithSuperclass_TestAsyncMessageWithMultipleArgumentsReply,
    TestWithSuperclass_TestAsyncMessageWithNoArgumentsReply,
#endif
    TestWithSuperclass_TestMessageWithMessageName,
    TestWithSwiftConditionallyAndEnabledBy_TestAsyncMessageReply,
    TestWithSwiftConditionally_TestAsyncMessageReply,
    TestWithSwiftImplementationAndSuperclass_LoadURL,
    TestWithSwiftImplementationAndSuperclass_SendString,
    TestWithSwiftImplementationAndSuperclass_SendStringAsyncReply,
    TestWithSwiftImplementationAndWantsDispatch_LoadURL,
    TestWithSwiftImplementationAndWantsDispatch_SendString,
    TestWithSwiftImplementation_AsyncEmptyReplyValueReply,
    TestWithSwiftImplementation_AsyncReplyValueReply,
    TestWithSwiftImplementation_SendCxxString,
    TestWithSwiftImplementation_SendDirect,
    TestWithSwiftImplementation_SendString,
    TestWithSwiftImplementation_SendStringAsyncReply,
    TestWithSwiftImplementation_SetDomainsReply,
#if PLATFORM(COCOA)
    TestWithSwiftImplementation_TakeCxxDecodedOnCocoaReply,
#endif
    TestWithSwiftImplementation_TakeCxxDecodedURL,
    TestWithSwiftTarget_SendString,
    TestWithSwiftTypesOptIn_CxxTypedMessageReply,
    TestWithSwiftTypesOptIn_SwiftTypedMessageReply,
    TestWithSwiftTypesOptIn_SwiftTypedMessageWithoutReply,
#if PLATFORM(COCOA) && ENABLE(SWIFT_TEST_FEATURE)
    TestWithSwiftTypes_ConditionalMessageReply,
#endif
    TestWithSwiftTypes_MessageWithBuffersAndPairsReply,
    TestWithSwiftTypes_MessageWithCxxTypesReply,
    TestWithSwiftTypes_MessageWithEmptyReplyReply,
    TestWithSwiftTypes_MessageWithMultipleRepliesReply,
    TestWithSwiftTypes_MessageWithRefsReply,
    TestWithSwiftTypes_MessageWithReplyReply,
    TestWithSwiftTypes_MessageWithTimesAndExpectedReply,
    TestWithSwiftTypes_MessageWithoutParameters,
    TestWithSwiftTypes_MessageWithoutReply,
    TestWithSwiftTypes_SyncHandlerMessageReply,
    TestWithSwiftTypes_SyncHandlerMessageWithCxxTypesReply,
#if PLATFORM(COCOA)
    TestWithSwiftTypes_SyncHandlerMessageWithOwnedTypesReply,
#endif
    TestWithSwiftTypes_SyncHandlerMessageWithoutReply,
    TestWithSwiftUntrusted_UntrustedOptionalOriginReply,
    TestWithSwiftUntrusted_UntrustedOriginReply,
    TestWithSwiftUntrusted_UntrustedOriginWithRepliesReply,
    TestWithSwiftUntrusted_UntrustedOriginWithUnnamedReplyReply,
    TestWithSwiftUntrusted_UntrustedOriginWithoutReply,
    TestWithSwiftWorkQueue_SendCxxDecodedReply,
    TestWithSwiftWorkQueue_SendCxxString,
    TestWithSwiftWorkQueue_SendCxxStringAsyncReply,
    TestWithSwiftWorkQueue_SendEmptyAsyncReply,
    TestWithSwiftWorkQueue_SendSharedMemoryReply,
    TestWithSwiftWorkQueue_SendString,
    TestWithSwiftWorkQueue_SendStringAsyncReply,
    TestWithSwift_TestAsyncMessageReply,
    TestWithSwift_TestMessageWithAliasedParameter,
    TestWithSwift_TestMessageWithCompletionHandlerReply,
    TestWithSwift_TestMessageWithEmptyReplyReply,
    TestWithSwift_TestThrowingMessageWithoutReply,
    TestWithValidator_AlwaysEnabled,
    TestWithValidator_EnabledIfPassValidation,
    TestWithValidator_EnabledIfSomeFeatureEnabledAndPassValidation,
    TestWithValidator_MessageWithReplyReply,
    TestWithWantsAsyncDispatch_TestMessage,
    TestWithWantsDispatchNoSyncMessages_TestMessage,
    TestWithWantsDispatch_TestMessage,
    TestWithWorkQueueSwiftImplementation_SendCxxString,
    TestWithWorkQueueSwiftImplementation_SendString,
    TestWithWorkQueueSwiftImplementation_SendStringAsyncReply,
    TestWithWorkQueueSwiftState_SendCxxString,
    TestWithWorkQueueSwiftState_SendString,
    TestWithWorkQueueSwiftState_SendStringAsyncReply,
    TestWithWorkQueueSwiftState_SendToReceiver,
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION && SOME_OTHER_MESSAGE_CONDITION))
    TestWithoutAttributes_AddEvent,
#endif
    TestWithoutAttributes_Close,
    TestWithoutAttributes_CreatePluginReply,
#if ENABLE(DEPRECATED_FEATURE)
    TestWithoutAttributes_DeprecatedOperation,
#endif
#if PLATFORM(MAC)
    TestWithoutAttributes_DidCreateWebProcessConnection,
#endif
    TestWithoutAttributes_DidReceivePolicyDecision,
#if ENABLE(FEATURE_FOR_TESTING)
    TestWithoutAttributes_ExperimentalOperation,
#endif
    TestWithoutAttributes_GetPluginsReply,
#if PLATFORM(MAC)
    TestWithoutAttributes_InterpretKeyEventReply,
#endif
#if ENABLE(TOUCH_EVENTS)
    TestWithoutAttributes_LoadSomething,
    TestWithoutAttributes_LoadSomethingElse,
#endif
    TestWithoutAttributes_LoadURL,
    TestWithoutAttributes_OpaqueTypeSecurityAssertionReply,
    TestWithoutAttributes_PreferencesDidChange,
    TestWithoutAttributes_RunJavaScriptAlertReply,
    TestWithoutAttributes_SendDoubleAndFloat,
    TestWithoutAttributes_SendInts,
    TestWithoutAttributes_SetVideoLayerID,
    TestWithoutAttributes_TemplateTest,
    TestWithoutAttributes_TestParameterAttributes,
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION || SOME_OTHER_MESSAGE_CONDITION))
    TestWithoutAttributes_TouchEvent,
#endif
    TestWithoutUsingIPCConnection_MessageWithArgument,
    TestWithoutUsingIPCConnection_MessageWithArgumentAndEmptyReply,
    TestWithoutUsingIPCConnection_MessageWithArgumentAndEmptyReplyReply,
    TestWithoutUsingIPCConnection_MessageWithArgumentAndReplyWithArgument,
    TestWithoutUsingIPCConnection_MessageWithArgumentAndReplyWithArgumentReply,
    TestWithoutUsingIPCConnection_MessageWithoutArgument,
    TestWithoutUsingIPCConnection_MessageWithoutArgumentAndEmptyReply,
    TestWithoutUsingIPCConnection_MessageWithoutArgumentAndEmptyReplyReply,
    TestWithoutUsingIPCConnection_MessageWithoutArgumentAndReplyWithArgument,
    TestWithoutUsingIPCConnection_MessageWithoutArgumentAndReplyWithArgumentReply,
    CancelAsyncReply,
    CancelSyncMessageReply,
#if PLATFORM(COCOA)
    InitializeConnection,
#endif
    InitializeStreamClientConnection,
    LegacySessionState,
    ProcessOutOfStreamMessage,
    SetStreamDestinationID,
    SyncMessageReply,
    FirstAsyncWithReply,
    LastAsyncWithoutReply = FirstAsyncWithReply - 1,
#if USE(AVFOUNDATION)
    TestWithCVPixelBuffer_ReceiveCVPixelBuffer,
#endif
    TestWithImageData_ReceiveImageData,
    TestWithLegacyReceiver_CreatePlugin,
    TestWithLegacyReceiver_GetPlugins,
#if PLATFORM(MAC)
    TestWithLegacyReceiver_InterpretKeyEvent,
#endif
    TestWithLegacyReceiver_OpaqueTypeSecurityAssertion,
    TestWithLegacyReceiver_RunJavaScriptAlert,
    TestWithSemaphore_ReceiveSemaphore,
    TestWithStreamSwiftImplementation_SendCxxDecoded,
    TestWithStreamSwiftImplementation_SendCxxStringAsync,
    TestWithStreamSwiftImplementation_SendStringAsync,
    TestWithStreamSwiftState_SendStringAsync,
    TestWithStreamSwiftTypes_SendCxxDecoded,
    TestWithStreamSwiftTypes_SendEmptyAsync,
    TestWithStreamSwiftTypes_SendStringAsync,
    TestWithStreamSwiftTypes_SendValuesAsync,
    TestWithStream_CallWithIdentifier,
    TestWithStream_SendStringAsync,
#if ENABLE(TEST_FEATURE)
    TestWithSuperclass_TestAsyncMessage,
    TestWithSuperclass_TestAsyncMessageAnyThread,
    TestWithSuperclass_TestAsyncMessageWithConnection,
    TestWithSuperclass_TestAsyncMessageWithMultipleArguments,
    TestWithSuperclass_TestAsyncMessageWithNoArguments,
#endif
    TestWithSwiftConditionallyAndEnabledBy_TestAsyncMessage,
    TestWithSwiftConditionally_TestAsyncMessage,
    TestWithSwiftImplementationAndSuperclass_SendStringAsync,
    TestWithSwiftImplementation_AsyncEmptyReplyValue,
    TestWithSwiftImplementation_AsyncReplyValue,
    TestWithSwiftImplementation_SendStringAsync,
    TestWithSwiftImplementation_SetDomains,
#if PLATFORM(COCOA)
    TestWithSwiftImplementation_TakeCxxDecodedOnCocoa,
#endif
    TestWithSwiftTypesOptIn_CxxTypedMessage,
    TestWithSwiftTypesOptIn_SwiftTypedMessage,
#if PLATFORM(COCOA) && ENABLE(SWIFT_TEST_FEATURE)
    TestWithSwiftTypes_ConditionalMessage,
#endif
    TestWithSwiftTypes_MessageWithBuffersAndPairs,
    TestWithSwiftTypes_MessageWithCxxTypes,
    TestWithSwiftTypes_MessageWithEmptyReply,
    TestWithSwiftTypes_MessageWithMultipleReplies,
    TestWithSwiftTypes_MessageWithRefs,
    TestWithSwiftTypes_MessageWithReply,
    TestWithSwiftTypes_MessageWithTimesAndExpected,
    TestWithSwiftTypes_SyncHandlerMessage,
    TestWithSwiftTypes_SyncHandlerMessageWithCxxTypes,
#if PLATFORM(COCOA)
    TestWithSwiftTypes_SyncHandlerMessageWithOwnedTypes,
#endif
    TestWithSwiftUntrusted_UntrustedOptionalOrigin,
    TestWithSwiftUntrusted_UntrustedOrigin,
    TestWithSwiftUntrusted_UntrustedOriginWithReplies,
    TestWithSwiftUntrusted_UntrustedOriginWithUnnamedReply,
    TestWithSwiftWorkQueue_SendCxxDecoded,
    TestWithSwiftWorkQueue_SendCxxStringAsync,
    TestWithSwiftWorkQueue_SendEmptyAsync,
    TestWithSwiftWorkQueue_SendSharedMemory,
    TestWithSwiftWorkQueue_SendStringAsync,
    TestWithSwift_TestAsyncMessage,
    TestWithSwift_TestMessageWithCompletionHandler,
    TestWithSwift_TestMessageWithEmptyReply,
    TestWithValidator_MessageWithReply,
    TestWithWorkQueueSwiftImplementation_SendStringAsync,
    TestWithWorkQueueSwiftState_SendStringAsync,
    TestWithoutAttributes_CreatePlugin,
    TestWithoutAttributes_GetPlugins,
#if PLATFORM(MAC)
    TestWithoutAttributes_InterpretKeyEvent,
#endif
    TestWithoutAttributes_OpaqueTypeSecurityAssertion,
    TestWithoutAttributes_RunJavaScriptAlert,
    FirstSynchronous,
    LastAsynchronous = FirstSynchronous - 1,
    TestWithLegacyReceiver_GetPluginProcessConnection,
    TestWithLegacyReceiver_TestMultipleAttributes,
    TestWithStreamSwiftImplementation_SendCxxEncodedSync,
    TestWithStreamSwiftImplementation_SendEmptySync,
    TestWithStreamSwiftImplementation_SendLaterSync,
    TestWithStreamSwiftImplementation_SendStringSync,
    TestWithStreamSwiftReplyValues_SendCxxEncodedSync,
    TestWithStreamSwiftReplyValues_SendLaterSync,
    TestWithStreamSwiftState_SendLaterSync,
    TestWithStreamSwiftState_SendStringSync,
    TestWithStreamSwiftTypes_SendEmptySync,
    TestWithStreamSwiftTypes_SendLentBytesSync,
    TestWithStreamSwiftTypes_SendSendRight,
    TestWithStreamSwiftTypes_SendStringSync,
    TestWithStreamSwift_SendStringSync,
#if PLATFORM(COCOA)
    TestWithStream_ReceiveMachSendRight,
    TestWithStream_SendAndReceiveMachSendRight,
#endif
    TestWithStream_SendStringSync,
    TestWithSuperclassAndWantsAsyncDispatch_TestSyncMessage,
    TestWithSuperclassAndWantsDispatch_TestSyncMessage,
    TestWithSuperclass_TestSyncMessage,
    TestWithSuperclass_TestSynchronousMessage,
    TestWithSwiftConditionallyAndEnabledBy_TestSyncMessage,
    TestWithSwiftConditionally_TestSyncMessage,
    TestWithSwiftImplementationAndSuperclass_TestSyncMessage,
    TestWithSwiftImplementationAndWantsDispatch_SendStringSync,
    TestWithSwiftImplementationAndWantsDispatch_TestSyncMessage,
    TestWithSwiftImplementation_SendStringSync,
    TestWithSwiftTarget_SendStringSync,
    TestWithSwiftTypesOptIn_CxxTypedSynchronousMessage,
    TestWithSwiftTypesOptIn_SwiftTypedSynchronousMessage,
    TestWithSwiftTypes_SynchronousMessage,
    TestWithSwiftTypes_SynchronousMessageWithoutParameters,
    TestWithSwiftTypes_SynchronousSyncHandlerMessage,
    TestWithSwiftWorkQueue_SendCxxStringSync,
    TestWithSwiftWorkQueue_SendSemaphoreSync,
    TestWithSwiftWorkQueue_SendStringSync,
    TestWithSwift_TestSyncMessage,
    TestWithSwift_TestThrowingMessageWithReply,
    TestWithWantsAsyncDispatch_TestSyncMessage,
    TestWithWantsDispatch_TestSyncMessage,
    TestWithWorkQueueSwiftImplementation_SendStringSync,
    TestWithWorkQueueSwiftState_SendStringSync,
    TestWithoutAttributes_GetPluginProcessConnection,
    TestWithoutAttributes_TestMultipleAttributes,
    WrappedAsyncMessageForTesting,
    Count,
    Invalid = Count,
    Last = Count - 1
};

namespace Detail {
struct MessageDescription {
    ASCIILiteral description;
    ReceiverName receiverName;
    bool messageAllowedWhenWaitingForSyncReply : 1;
    bool messageAllowedWhenWaitingForUnboundedSyncReply : 1;
    bool isAsyncReply : 1;
    ProcessName dispatchedFrom;
    ProcessName dispatchedTo;
};

using MessageDescriptionsArray = std::array<MessageDescription, static_cast<size_t>(MessageName::Count) + 1>;
extern const MessageDescriptionsArray messageDescriptions;

}

inline ReceiverName receiverName(MessageName messageName)
{
    messageName = std::min(messageName, MessageName::Last);
    return Detail::messageDescriptions[static_cast<size_t>(messageName)].receiverName;
}

inline ASCIILiteral description(MessageName messageName)
{
    messageName = std::min(messageName, MessageName::Last);
    return Detail::messageDescriptions[static_cast<size_t>(messageName)].description;
}

inline bool messageAllowedWhenWaitingForSyncReply(MessageName messageName)
{
    messageName = std::min(messageName, MessageName::Last);
    return Detail::messageDescriptions[static_cast<size_t>(messageName)].messageAllowedWhenWaitingForSyncReply;
}

inline bool messageAllowedWhenWaitingForUnboundedSyncReply(MessageName messageName)
{
    messageName = std::min(messageName, MessageName::Last);
    return Detail::messageDescriptions[static_cast<size_t>(messageName)].messageAllowedWhenWaitingForUnboundedSyncReply;
}

inline bool messageIsReplyToAsyncWithReply(MessageName messageName)
{
    messageName = std::min(messageName, MessageName::Last);
    return Detail::messageDescriptions[static_cast<size_t>(messageName)].isAsyncReply;
}

constexpr bool messageIsSync(MessageName name)
{
    return name >= MessageName::FirstSynchronous;
}

constexpr bool messageIsAsyncWithReply(MessageName name)
{
    return name >= MessageName::FirstAsyncWithReply && name < MessageName::FirstSynchronous;
}

ASCIILiteral processLiteral(ProcessName);
ASCIILiteral dispatchedFrom(MessageName);
ASCIILiteral dispatchedTo(MessageName);

} // namespace IPC

namespace WTF {

template<> constexpr bool isValidEnum<IPC::MessageName>(std::underlying_type_t<IPC::MessageName> messageName)
{
    return messageName <= std::to_underlying(IPC::MessageName::Last);
}

} // namespace WTF
