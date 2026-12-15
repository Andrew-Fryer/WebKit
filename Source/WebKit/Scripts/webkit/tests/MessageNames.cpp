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
#include "MessageNames.h"

namespace IPC::Detail {

const MessageDescriptionsArray messageDescriptions {
#if USE(AVFOUNDATION)
    MessageDescription { "TestWithCVPixelBuffer_ReceiveCVPixelBufferReply"_s, ReceiverName::TestWithCVPixelBuffer, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithCVPixelBuffer_SendCVPixelBuffer"_s, ReceiverName::TestWithCVPixelBuffer, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithDeferSendingOption_MultipleIndices"_s, ReceiverName::TestWithDeferSendingOption, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithDeferSendingOption_NoIndices"_s, ReceiverName::TestWithDeferSendingOption, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithDeferSendingOption_NoOptions"_s, ReceiverName::TestWithDeferSendingOption, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithDeferSendingOption_OneIndex"_s, ReceiverName::TestWithDeferSendingOption, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithDescribeArgumentsOnEveryPort_TestMessage"_s, ReceiverName::TestWithDescribeArgumentsOnEveryPort, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithDispatchedFromAndTo_AlwaysEnabled"_s, ReceiverName::TestWithDispatchedFromAndTo, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithDispatchedFromAndTo_UntrustedOrigin"_s, ReceiverName::TestWithDispatchedFromAndTo, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithEnabledByAndConjunction_AlwaysEnabled"_s, ReceiverName::TestWithEnabledByAndConjunction, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithEnabledByOrConjunction_AlwaysEnabled"_s, ReceiverName::TestWithEnabledByOrConjunction, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithEnabledBy_AlwaysEnabled"_s, ReceiverName::TestWithEnabledBy, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithEnabledBy_ConditionallyEnabled"_s, ReceiverName::TestWithEnabledBy, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithEnabledBy_ConditionallyEnabledAnd"_s, ReceiverName::TestWithEnabledBy, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithEnabledBy_ConditionallyEnabledOr"_s, ReceiverName::TestWithEnabledBy, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA) || PLATFORM(GTK)
    MessageDescription { "TestWithIfMessage_LoadURL"_s, ReceiverName::TestWithIfMessage, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithImageData_ReceiveImageDataReply"_s, ReceiverName::TestWithImageData, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithImageData_SendBitmapOrText"_s, ReceiverName::TestWithImageData, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithImageData_SendImageData"_s, ReceiverName::TestWithImageData, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION && SOME_OTHER_MESSAGE_CONDITION))
    MessageDescription { "TestWithLegacyReceiver_AddEvent"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithLegacyReceiver_Close"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_CreatePluginReply"_s, ReceiverName::TestWithLegacyReceiver, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if ENABLE(DEPRECATED_FEATURE)
    MessageDescription { "TestWithLegacyReceiver_DeprecatedOperation"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
#if PLATFORM(MAC)
    MessageDescription { "TestWithLegacyReceiver_DidCreateWebProcessConnection"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithLegacyReceiver_DidReceivePolicyDecision"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if ENABLE(FEATURE_FOR_TESTING)
    MessageDescription { "TestWithLegacyReceiver_ExperimentalOperation"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithLegacyReceiver_GetPluginsReply"_s, ReceiverName::TestWithLegacyReceiver, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(MAC)
    MessageDescription { "TestWithLegacyReceiver_InterpretKeyEventReply"_s, ReceiverName::TestWithLegacyReceiver, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#endif
#if ENABLE(TOUCH_EVENTS)
    MessageDescription { "TestWithLegacyReceiver_LoadSomething"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_LoadSomethingElse"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithLegacyReceiver_LoadURL"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_OpaqueTypeSecurityAssertionReply"_s, ReceiverName::TestWithLegacyReceiver, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_PreferencesDidChange"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_RunJavaScriptAlertReply"_s, ReceiverName::TestWithLegacyReceiver, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_SendDoubleAndFloat"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_SendInts"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_SetVideoLayerID"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_TemplateTest"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_TestParameterAttributes"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION || SOME_OTHER_MESSAGE_CONDITION))
    MessageDescription { "TestWithLegacyReceiver_TouchEvent"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithMultiLineExtendedAttributes_AlwaysEnabled"_s, ReceiverName::TestWithMultiLineExtendedAttributes, false, false, false, ProcessName::GPU, ProcessName::WebContent },
    MessageDescription { "TestWithMultipleDispatchedFrom_AlwaysEnabled"_s, ReceiverName::TestWithMultipleDispatchedFrom, false, false, false, ProcessName::Unknown, ProcessName::UI },
    MessageDescription { "TestWithSemaphore_ReceiveSemaphoreReply"_s, ReceiverName::TestWithSemaphore, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSemaphore_SendSemaphore"_s, ReceiverName::TestWithSemaphore, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSpanOfConst_TestSpanOfConstFloat"_s, ReceiverName::TestWithSpanOfConst, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSpanOfConst_TestSpanOfConstFloatSegments"_s, ReceiverName::TestWithSpanOfConst, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamBatched_SendString"_s, ReceiverName::TestWithStreamBatched, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamBuffer_SendStreamBuffer"_s, ReceiverName::TestWithStreamBuffer, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamServerConnectionHandle_SendStreamServerConnection"_s, ReceiverName::TestWithStreamServerConnectionHandle, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftEnabledBy_SendString"_s, ReceiverName::TestWithStreamSwiftEnabledBy, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithStreamSwiftImplementation_SendCocoaValue"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithStreamSwiftImplementation_SendCxxDecodedReply"_s, ReceiverName::TestWithStreamSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendCxxString"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendCxxStringAsyncReply"_s, ReceiverName::TestWithStreamSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendEmpty"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendLentBytes"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendSendRight"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendString"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendStringAsyncReply"_s, ReceiverName::TestWithStreamSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendValues"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendWithConnection"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftLentState_Draw"_s, ReceiverName::TestWithStreamSwiftLentState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftLentState_FillPath"_s, ReceiverName::TestWithStreamSwiftLentState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftLentState_Reset"_s, ReceiverName::TestWithStreamSwiftLentState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftLentState_SetLabel"_s, ReceiverName::TestWithStreamSwiftLentState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftLentState_SetSemaphore"_s, ReceiverName::TestWithStreamSwiftLentState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftLentState_SetValues"_s, ReceiverName::TestWithStreamSwiftLentState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithStreamSwiftRecordable_Draw"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithStreamSwiftRecordable_DrawGlyphs"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_DrawRun"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_FillPath"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_Reset"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_SetLabel"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_SetLabelSource"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_SetMatrix"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_SetSemaphore"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_SetSource"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftRecordable_SetValues"_s, ReceiverName::TestWithStreamSwiftRecordable, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendCxxString"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendStringAsyncReply"_s, ReceiverName::TestWithStreamSwiftState, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendToReceiver"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendValues"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendWithConnection"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendCxxDecodedReply"_s, ReceiverName::TestWithStreamSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendCxxString"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendEmptyAsyncReply"_s, ReceiverName::TestWithStreamSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendLentBytes"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendSemaphore"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendString"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendStringAsyncReply"_s, ReceiverName::TestWithStreamSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendValues"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendValuesAsyncReply"_s, ReceiverName::TestWithStreamSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwift_SendLentView"_s, ReceiverName::TestWithStreamSwift, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwift_SendString"_s, ReceiverName::TestWithStreamSwift, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStream_CallWithIdentifierReply"_s, ReceiverName::TestWithStream, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithStream_SendMachSendRight"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithStream_SendString"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStream_SendStringAsyncReply"_s, ReceiverName::TestWithStream, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclassAndWantsAsyncDispatch_LoadURL"_s, ReceiverName::TestWithSuperclassAndWantsAsyncDispatch, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclassAndWantsDispatch_LoadURL"_s, ReceiverName::TestWithSuperclassAndWantsDispatch, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_LoadURL"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if ENABLE(TEST_FEATURE)
    MessageDescription { "TestWithSuperclass_TestAsyncMessageAnyThreadReply"_s, ReceiverName::TestWithSuperclass, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageReply"_s, ReceiverName::TestWithSuperclass, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageWithConnectionReply"_s, ReceiverName::TestWithSuperclass, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageWithMultipleArgumentsReply"_s, ReceiverName::TestWithSuperclass, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageWithNoArgumentsReply"_s, ReceiverName::TestWithSuperclass, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSuperclass_TestMessageWithMessageName"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftConditionallyAndEnabledBy_TestAsyncMessageReply"_s, ReceiverName::TestWithSwiftConditionallyAndEnabledBy, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftConditionally_TestAsyncMessageReply"_s, ReceiverName::TestWithSwiftConditionally, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndSuperclass_LoadURL"_s, ReceiverName::TestWithSwiftImplementationAndSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndSuperclass_SendString"_s, ReceiverName::TestWithSwiftImplementationAndSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndSuperclass_SendStringAsyncReply"_s, ReceiverName::TestWithSwiftImplementationAndSuperclass, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndWantsDispatch_LoadURL"_s, ReceiverName::TestWithSwiftImplementationAndWantsDispatch, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndWantsDispatch_SendString"_s, ReceiverName::TestWithSwiftImplementationAndWantsDispatch, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_AsyncEmptyReplyValueReply"_s, ReceiverName::TestWithSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_AsyncReplyValueReply"_s, ReceiverName::TestWithSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SendCxxString"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SendDirect"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SendString"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SendStringAsyncReply"_s, ReceiverName::TestWithSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SetDomainsReply"_s, ReceiverName::TestWithSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithSwiftImplementation_TakeCxxDecodedOnCocoaReply"_s, ReceiverName::TestWithSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftImplementation_TakeCxxDecodedURL"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTarget_SendString"_s, ReceiverName::TestWithSwiftTarget, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypesOptIn_CxxTypedMessageReply"_s, ReceiverName::TestWithSwiftTypesOptIn, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypesOptIn_SwiftTypedMessageReply"_s, ReceiverName::TestWithSwiftTypesOptIn, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypesOptIn_SwiftTypedMessageWithoutReply"_s, ReceiverName::TestWithSwiftTypesOptIn, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA) && ENABLE(SWIFT_TEST_FEATURE)
    MessageDescription { "TestWithSwiftTypes_ConditionalMessageReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftTypes_MessageWithBuffersAndPairsReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithCxxTypesReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithEmptyReplyReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithMultipleRepliesReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithRefsReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithReplyReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithTimesAndExpectedReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithoutParameters"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithoutReply"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessageReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessageWithCxxTypesReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessageWithOwnedTypesReply"_s, ReceiverName::TestWithSwiftTypes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessageWithoutReply"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOptionalOriginReply"_s, ReceiverName::TestWithSwiftUntrusted, false, false, true, ProcessName::UI, ProcessName::WebContent },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOriginReply"_s, ReceiverName::TestWithSwiftUntrusted, false, false, true, ProcessName::UI, ProcessName::WebContent },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOriginWithRepliesReply"_s, ReceiverName::TestWithSwiftUntrusted, false, false, true, ProcessName::UI, ProcessName::WebContent },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOriginWithUnnamedReplyReply"_s, ReceiverName::TestWithSwiftUntrusted, false, false, true, ProcessName::UI, ProcessName::WebContent },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOriginWithoutReply"_s, ReceiverName::TestWithSwiftUntrusted, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithSwiftWorkQueue_SendCxxDecodedReply"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendCxxString"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendCxxStringAsyncReply"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendEmptyAsyncReply"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendSharedMemoryReply"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendString"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendStringAsyncReply"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestAsyncMessageReply"_s, ReceiverName::TestWithSwift, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestMessageWithAliasedParameter"_s, ReceiverName::TestWithSwift, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestMessageWithCompletionHandlerReply"_s, ReceiverName::TestWithSwift, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestMessageWithEmptyReplyReply"_s, ReceiverName::TestWithSwift, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestThrowingMessageWithoutReply"_s, ReceiverName::TestWithSwift, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithValidator_AlwaysEnabled"_s, ReceiverName::TestWithValidator, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithValidator_EnabledIfPassValidation"_s, ReceiverName::TestWithValidator, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithValidator_EnabledIfSomeFeatureEnabledAndPassValidation"_s, ReceiverName::TestWithValidator, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithValidator_MessageWithReplyReply"_s, ReceiverName::TestWithValidator, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWantsAsyncDispatch_TestMessage"_s, ReceiverName::TestWithWantsAsyncDispatch, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWantsDispatchNoSyncMessages_TestMessage"_s, ReceiverName::TestWithWantsDispatchNoSyncMessages, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWantsDispatch_TestMessage"_s, ReceiverName::TestWithWantsDispatch, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftImplementation_SendCxxString"_s, ReceiverName::TestWithWorkQueueSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftImplementation_SendString"_s, ReceiverName::TestWithWorkQueueSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftImplementation_SendStringAsyncReply"_s, ReceiverName::TestWithWorkQueueSwiftImplementation, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftState_SendCxxString"_s, ReceiverName::TestWithWorkQueueSwiftState, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftState_SendString"_s, ReceiverName::TestWithWorkQueueSwiftState, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftState_SendStringAsyncReply"_s, ReceiverName::TestWithWorkQueueSwiftState, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftState_SendToReceiver"_s, ReceiverName::TestWithWorkQueueSwiftState, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION && SOME_OTHER_MESSAGE_CONDITION))
    MessageDescription { "TestWithoutAttributes_AddEvent"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithoutAttributes_Close"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_CreatePluginReply"_s, ReceiverName::TestWithoutAttributes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if ENABLE(DEPRECATED_FEATURE)
    MessageDescription { "TestWithoutAttributes_DeprecatedOperation"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
#if PLATFORM(MAC)
    MessageDescription { "TestWithoutAttributes_DidCreateWebProcessConnection"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithoutAttributes_DidReceivePolicyDecision"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if ENABLE(FEATURE_FOR_TESTING)
    MessageDescription { "TestWithoutAttributes_ExperimentalOperation"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithoutAttributes_GetPluginsReply"_s, ReceiverName::TestWithoutAttributes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(MAC)
    MessageDescription { "TestWithoutAttributes_InterpretKeyEventReply"_s, ReceiverName::TestWithoutAttributes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
#endif
#if ENABLE(TOUCH_EVENTS)
    MessageDescription { "TestWithoutAttributes_LoadSomething"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_LoadSomethingElse"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithoutAttributes_LoadURL"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_OpaqueTypeSecurityAssertionReply"_s, ReceiverName::TestWithoutAttributes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_PreferencesDidChange"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_RunJavaScriptAlertReply"_s, ReceiverName::TestWithoutAttributes, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_SendDoubleAndFloat"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_SendInts"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_SetVideoLayerID"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_TemplateTest"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_TestParameterAttributes"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if (ENABLE(TOUCH_EVENTS) && (NESTED_MESSAGE_CONDITION || SOME_OTHER_MESSAGE_CONDITION))
    MessageDescription { "TestWithoutAttributes_TouchEvent"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithArgument"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithArgumentAndEmptyReply"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithArgumentAndEmptyReplyReply"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithArgumentAndReplyWithArgument"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithArgumentAndReplyWithArgumentReply"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithoutArgument"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithoutArgumentAndEmptyReply"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithoutArgumentAndEmptyReplyReply"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithoutArgumentAndReplyWithArgument"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutUsingIPCConnection_MessageWithoutArgumentAndReplyWithArgumentReply"_s, ReceiverName::TestWithoutUsingIPCConnection, false, false, true, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "CancelAsyncReply"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "CancelSyncMessageReply"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "InitializeConnection"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "InitializeStreamClientConnection"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "LegacySessionState"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "ProcessOutOfStreamMessage"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "SetStreamDestinationID"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "SyncMessageReply"_s, ReceiverName::IPC, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if USE(AVFOUNDATION)
    MessageDescription { "TestWithCVPixelBuffer_ReceiveCVPixelBuffer"_s, ReceiverName::TestWithCVPixelBuffer, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithImageData_ReceiveImageData"_s, ReceiverName::TestWithImageData, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_CreatePlugin"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_GetPlugins"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(MAC)
    MessageDescription { "TestWithLegacyReceiver_InterpretKeyEvent"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithLegacyReceiver_OpaqueTypeSecurityAssertion"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_RunJavaScriptAlert"_s, ReceiverName::TestWithLegacyReceiver, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSemaphore_ReceiveSemaphore"_s, ReceiverName::TestWithSemaphore, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendCxxDecoded"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendCxxStringAsync"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendStringAsync"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendStringAsync"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendCxxDecoded"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendEmptyAsync"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendStringAsync"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendValuesAsync"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStream_CallWithIdentifier"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStream_SendStringAsync"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if ENABLE(TEST_FEATURE)
    MessageDescription { "TestWithSuperclass_TestAsyncMessage"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageAnyThread"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageWithConnection"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageWithMultipleArguments"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestAsyncMessageWithNoArguments"_s, ReceiverName::TestWithSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftConditionallyAndEnabledBy_TestAsyncMessage"_s, ReceiverName::TestWithSwiftConditionallyAndEnabledBy, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftConditionally_TestAsyncMessage"_s, ReceiverName::TestWithSwiftConditionally, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndSuperclass_SendStringAsync"_s, ReceiverName::TestWithSwiftImplementationAndSuperclass, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_AsyncEmptyReplyValue"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_AsyncReplyValue"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SendStringAsync"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SetDomains"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithSwiftImplementation_TakeCxxDecodedOnCocoa"_s, ReceiverName::TestWithSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftTypesOptIn_CxxTypedMessage"_s, ReceiverName::TestWithSwiftTypesOptIn, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypesOptIn_SwiftTypedMessage"_s, ReceiverName::TestWithSwiftTypesOptIn, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA) && ENABLE(SWIFT_TEST_FEATURE)
    MessageDescription { "TestWithSwiftTypes_ConditionalMessage"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftTypes_MessageWithBuffersAndPairs"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithCxxTypes"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithEmptyReply"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithMultipleReplies"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithRefs"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithReply"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_MessageWithTimesAndExpected"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessage"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessageWithCxxTypes"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithSwiftTypes_SyncHandlerMessageWithOwnedTypes"_s, ReceiverName::TestWithSwiftTypes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOptionalOrigin"_s, ReceiverName::TestWithSwiftUntrusted, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOrigin"_s, ReceiverName::TestWithSwiftUntrusted, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOriginWithReplies"_s, ReceiverName::TestWithSwiftUntrusted, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithSwiftUntrusted_UntrustedOriginWithUnnamedReply"_s, ReceiverName::TestWithSwiftUntrusted, false, false, false, ProcessName::WebContent, ProcessName::UI },
    MessageDescription { "TestWithSwiftWorkQueue_SendCxxDecoded"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendCxxStringAsync"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendEmptyAsync"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendSharedMemory"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendStringAsync"_s, ReceiverName::TestWithSwiftWorkQueue, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestAsyncMessage"_s, ReceiverName::TestWithSwift, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestMessageWithCompletionHandler"_s, ReceiverName::TestWithSwift, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestMessageWithEmptyReply"_s, ReceiverName::TestWithSwift, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithValidator_MessageWithReply"_s, ReceiverName::TestWithValidator, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftImplementation_SendStringAsync"_s, ReceiverName::TestWithWorkQueueSwiftImplementation, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftState_SendStringAsync"_s, ReceiverName::TestWithWorkQueueSwiftState, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_CreatePlugin"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_GetPlugins"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(MAC)
    MessageDescription { "TestWithoutAttributes_InterpretKeyEvent"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithoutAttributes_OpaqueTypeSecurityAssertion"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_RunJavaScriptAlert"_s, ReceiverName::TestWithoutAttributes, false, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_GetPluginProcessConnection"_s, ReceiverName::TestWithLegacyReceiver, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithLegacyReceiver_TestMultipleAttributes"_s, ReceiverName::TestWithLegacyReceiver, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendCxxEncodedSync"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendEmptySync"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendLaterSync"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftImplementation_SendStringSync"_s, ReceiverName::TestWithStreamSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftReplyValues_SendCxxEncodedSync"_s, ReceiverName::TestWithStreamSwiftReplyValues, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftReplyValues_SendLaterSync"_s, ReceiverName::TestWithStreamSwiftReplyValues, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendLaterSync"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftState_SendStringSync"_s, ReceiverName::TestWithStreamSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendEmptySync"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendLentBytesSync"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendSendRight"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwiftTypes_SendStringSync"_s, ReceiverName::TestWithStreamSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStreamSwift_SendStringSync"_s, ReceiverName::TestWithStreamSwift, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#if PLATFORM(COCOA)
    MessageDescription { "TestWithStream_ReceiveMachSendRight"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithStream_SendAndReceiveMachSendRight"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
#endif
    MessageDescription { "TestWithStream_SendStringSync"_s, ReceiverName::TestWithStream, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclassAndWantsAsyncDispatch_TestSyncMessage"_s, ReceiverName::TestWithSuperclassAndWantsAsyncDispatch, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclassAndWantsDispatch_TestSyncMessage"_s, ReceiverName::TestWithSuperclassAndWantsDispatch, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestSyncMessage"_s, ReceiverName::TestWithSuperclass, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSuperclass_TestSynchronousMessage"_s, ReceiverName::TestWithSuperclass, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftConditionallyAndEnabledBy_TestSyncMessage"_s, ReceiverName::TestWithSwiftConditionallyAndEnabledBy, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftConditionally_TestSyncMessage"_s, ReceiverName::TestWithSwiftConditionally, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndSuperclass_TestSyncMessage"_s, ReceiverName::TestWithSwiftImplementationAndSuperclass, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndWantsDispatch_SendStringSync"_s, ReceiverName::TestWithSwiftImplementationAndWantsDispatch, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementationAndWantsDispatch_TestSyncMessage"_s, ReceiverName::TestWithSwiftImplementationAndWantsDispatch, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftImplementation_SendStringSync"_s, ReceiverName::TestWithSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTarget_SendStringSync"_s, ReceiverName::TestWithSwiftTarget, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypesOptIn_CxxTypedSynchronousMessage"_s, ReceiverName::TestWithSwiftTypesOptIn, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypesOptIn_SwiftTypedSynchronousMessage"_s, ReceiverName::TestWithSwiftTypesOptIn, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SynchronousMessage"_s, ReceiverName::TestWithSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SynchronousMessageWithoutParameters"_s, ReceiverName::TestWithSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftTypes_SynchronousSyncHandlerMessage"_s, ReceiverName::TestWithSwiftTypes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendCxxStringSync"_s, ReceiverName::TestWithSwiftWorkQueue, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendSemaphoreSync"_s, ReceiverName::TestWithSwiftWorkQueue, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwiftWorkQueue_SendStringSync"_s, ReceiverName::TestWithSwiftWorkQueue, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestSyncMessage"_s, ReceiverName::TestWithSwift, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithSwift_TestThrowingMessageWithReply"_s, ReceiverName::TestWithSwift, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWantsAsyncDispatch_TestSyncMessage"_s, ReceiverName::TestWithWantsAsyncDispatch, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWantsDispatch_TestSyncMessage"_s, ReceiverName::TestWithWantsDispatch, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftImplementation_SendStringSync"_s, ReceiverName::TestWithWorkQueueSwiftImplementation, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithWorkQueueSwiftState_SendStringSync"_s, ReceiverName::TestWithWorkQueueSwiftState, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_GetPluginProcessConnection"_s, ReceiverName::TestWithoutAttributes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "TestWithoutAttributes_TestMultipleAttributes"_s, ReceiverName::TestWithoutAttributes, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "WrappedAsyncMessageForTesting"_s, ReceiverName::IPC, true, false, false, ProcessName::Unknown, ProcessName::Unknown },
    MessageDescription { "<invalid message name>"_s, ReceiverName::Invalid, false, false, false, ProcessName::Unknown, ProcessName::Unknown }
};

} // namespace IPC::Detail

namespace IPC {

ASCIILiteral processLiteral(ProcessName name)
{
    switch (name) {
    case ProcessName::UI:
        return "UI";
    case ProcessName::Networking:
        return "Networking";
    case ProcessName::GPU:
        return "GPU";
    case ProcessName::WebContent:
        return "WebContent";
    case ProcessName::Model:
        return "Model";
    case ProcessName::Unknown:
        return "Unknown";
    default:
        RELEASE_ASSERT_NOT_REACHED();
    }
};

ASCIILiteral dispatchedFrom(MessageName name)
{
    return processLiteral(Detail::messageDescriptions[static_cast<size_t>(name)].dispatchedFrom);
};

ASCIILiteral dispatchedTo(MessageName name)
{
    return processLiteral(Detail::messageDescriptions[static_cast<size_t>(name)].dispatchedTo);
};

} // namespace IPC
