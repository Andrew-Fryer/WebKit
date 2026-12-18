# Copyright (C) 2010-2025 Apple Inc. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
# 1.  Redistributions of source code must retain the above copyright
#     notice, this list of conditions and the following disclaimer.
# 2.  Redistributions in binary form must reproduce the above copyright
#     notice, this list of conditions and the following disclaimer in the
#     documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS'' AND
# ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
# WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS BE LIABLE FOR
# ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import collections
import itertools
import re
import sys

from webkit.opaque_ipc_types import opaque_ipc_types
from webkit.untrusted_origins import unwrap_if_untrusted, unwrap_untrusted
from webkit import parser
from webkit import swift_types
from webkit.model import CXX_SENDERS_ATTRIBUTE, DESCRIBE_ARGUMENTS_ON_EVERY_PORT_ATTRIBUTE, NOT_RECORDED_ATTRIBUTE, CXX_DECODED_ATTRIBUTE, CXX_DECODED_TAKERS_ATTRIBUTE, SENT_FROM_CXX_ATTRIBUTE, SWIFT_SENDS_WITH_REPLY_ATTRIBUTE, CXX_ENCODED_REPLY_ATTRIBUTE, SWIFT_REPLY_VALUE_ATTRIBUTE, LENT_ATTRIBUTE, WANTS_CONNECTION_ATTRIBUTE, SWIFT_MAY_DECLINE_ATTRIBUTE, SWIFT_SYNC_HANDLER_ATTRIBUTE, SWIFT_COMPLETION_HANDLER_ATTRIBUTE, BUILTIN_ATTRIBUTE, SYNCHRONOUS_ATTRIBUTE, ALLOWEDWHENWAITINGFORSYNCREPLY_ATTRIBUTE, ALLOWEDWHENWAITINGFORSYNCREPLYDURINGUNBOUNDEDIPC_ATTRIBUTE, MAINTHREADCALLBACK_ATTRIBUTE, ANYTHREADCALLBACK_ATTRIBUTE, STREAM_ATTRIBUTE, WORK_QUEUE_ATTRIBUTE, CALL_WITH_REPLY_ID_ATTRIBUTE, NOT_USING_IPC_CONNECTION_ATTRIBUTE, WANTS_DISPATCH_MESSAGE_ATTRIBUTE, WANTS_ASYNC_DISPATCH_MESSAGE_ATTRIBUTE, SWIFT_ACTOR_ATTRIBUTE, SWIFT_DESTINATION_ID_ATTRIBUTE, MessageReceiver, Message, has_cxx_stream_sender

# The coder generated Swift uses for a [Lent] argument, whose bytes are lent to its handler.
LENT_BYTES_CODER = 'IPC.LentBytes'

_license_header = """/*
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
"""

NOT_STREAM_ENCODABLE_ATTRIBUTE = 'NotStreamEncodable'
NOT_STREAM_ENCODABLE_REPLY_ATTRIBUTE = 'NotStreamEncodableReply'
STREAM_BATCHED_ATTRIBUTE = 'StreamBatched'
CAN_DISPATCH_OUT_OF_ORDER_ATTRIBUTE = 'CanDispatchOutOfOrder'
REPLY_CAN_DISPATCH_OUT_OF_ORDER_ATTRIBUTE = 'ReplyCanDispatchOutOfOrder'

PROCESS_NAMES = ["UI", "Networking", "GPU", "WebContent", "Model"]

attributes_to_generate_validators = {
    "messageAllowedWhenWaitingForSyncReply": [ALLOWEDWHENWAITINGFORSYNCREPLY_ATTRIBUTE, SYNCHRONOUS_ATTRIBUTE, STREAM_ATTRIBUTE],
    "messageAllowedWhenWaitingForUnboundedSyncReply": [ALLOWEDWHENWAITINGFORSYNCREPLYDURINGUNBOUNDEDIPC_ATTRIBUTE],
}

def receiver_enumerator_order_key(receiver_name):
    if receiver_name == 'IPC':
        return 1
    return 0


class MessageEnumerator(object):

    def __init__(self, receiver, messages):
        self.receiver = receiver
        self.messages = messages

    def __str__(self):
        if self.messages[0].has_attribute(BUILTIN_ATTRIBUTE):
            return self.messages[0].name
        return '%s_%s' % (self.receiver.name, self.messages[0].name)

    def condition(self):
        conditions = [message.condition for message in self.messages]
        if any([condition is None for condition in conditions]):
            return None
        return " || ".join(conditions)

    def synchronous(self):
        is_synchronous = self.messages[0].has_attribute(SYNCHRONOUS_ATTRIBUTE)
        assert(all([message.has_attribute(SYNCHRONOUS_ATTRIBUTE) == is_synchronous for message in self.messages]))
        return is_synchronous

    def has_async_reply(self):
        def message_has_async_reply(message):
            return (not message.is_async_reply
                    and message.reply_parameters is not None
                    and not message.has_attribute(SYNCHRONOUS_ATTRIBUTE)
                    and not self.receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE))
        has_async_reply = message_has_async_reply(self.messages[0])
        assert (all([message_has_async_reply(message) == has_async_reply for message in self.messages]))
        return has_async_reply

    @classmethod
    def sort_key(cls, obj):
        return obj.synchronous(), obj.has_async_reply(), receiver_enumerator_order_key(obj.receiver.name), str(obj)


def get_message_enumerators(receivers):
    enumerators = []
    for receiver in receivers:
        receiver_enumerators = {}
        for message in receiver.messages:
            if message.name not in receiver_enumerators:
                receiver_enumerators[message.name] = MessageEnumerator(receiver, messages=[message])
            else:
                receiver_enumerators[message.name].messages.append(message)
        enumerators += receiver_enumerators.values()
    assert(len(enumerators) == len(set(enumerators)))
    return sorted(enumerators, key=MessageEnumerator.sort_key)


def get_receiver_enumerators(receivers):
    return sorted((r.name for r in receivers), key=lambda n: (receiver_enumerator_order_key(n), n))


def messages_header_filename(receiver):
    return '%sMessages.h' % receiver.name


def surround_in_condition(string, condition):
    if not condition:
        return string
    return '#if %s\n%s#endif\n' % (condition, string)


# The C++-decoded arguments of a receiver's messages that take Swift types: (message, parameter) pairs.
def cxx_decoded_parameters(receiver):
    return [(message, parameter) for message in receiver.messages if receiver.takes_swift_types(message) for parameter in message.parameters if parameter.has_attribute(CXX_DECODED_ATTRIBUTE)]


# For a receiver with 'CxxDecodedTakers': each type that a C++-decoded argument has, once, in order, with the conditions of
# the messages that have it (None for a message without one, which makes the type's functions unconditional).
def cxx_decoded_taker_types(receiver):
    if not receiver.has_attribute(CXX_DECODED_TAKERS_ATTRIBUTE):
        return []
    conditions_by_type = {}
    for message, parameter in cxx_decoded_parameters(receiver):
        conditions = conditions_by_type.setdefault(parameter.type, [])
        if message.condition not in conditions:
            conditions.append(message.condition)
    return [(type, conditions_by_type[type]) for type in sorted(conditions_by_type)]


# For a receiver with 'CxxDecodedTakers': the messages whose reply C++ encodes, which get an encoder of their reply.
def cxx_encoded_reply_messages(receiver):
    if not receiver.has_attribute(CXX_DECODED_TAKERS_ATTRIBUTE):
        return []
    return [message for message in receiver.messages if receiver.takes_swift_types(message) and message.has_attribute(CXX_ENCODED_REPLY_ATTRIBUTE) and message.reply_parameters]


# The encoder takes a reply of a type that must be moved by rvalue reference, and moves it into the encoder.
def cxx_encoded_reply_function(message, named_parameters):
    assert len(message.reply_parameters) == 1, 'ERROR: Message %s has several reply parameters, which an encoder of a CxxEncodedReply reply does not take' % message.name
    type = message.reply_parameters[0].type
    parameter_type = '%s&&' % type if type_must_be_moved(type) else 'const %s&' % type
    return 'encode%sReply(IPC::SwiftReplyEncoder&%s, %s%s)' % (message.name, ' encoder' if named_parameters else '', parameter_type, ' reply' if named_parameters else '')


def cxx_encoded_reply_argument(message):
    return 'WTF::move(reply)' if type_must_be_moved(message.reply_parameters[0].type) else 'reply'


def surround_in_conditions(string, conditions):
    if None in conditions:
        return string
    return surround_in_condition(string, ' || '.join('(%s)' % condition for condition in conditions) if len(conditions) > 1 else conditions[0])


# The name of the IPC::CxxDecodedArgument that a C++-decoded argument arrives in, in namespace CxxDecodedArguments::Receiver.
def cxx_decoded_argument_name(message, parameter):
    return '%s%s%s' % (message.name, parameter.name[0].upper(), parameter.name[1:])


def if_swift_enabled(receiver, result, swift_steps, cpp_steps):
    if receiver.swift_receiver:
        swift_steps(result)
    elif receiver.swift_receiver_build_enabled_by:
        result.append('#if ENABLE(%s)\n' % receiver.swift_receiver_build_enabled_by)
        swift_steps(result)
        if cpp_steps:
            result.append('#else // ENABLE(%s)\n' % receiver.swift_receiver_build_enabled_by)
            cpp_steps(result)
        result.append('#endif // ENABLE(%s)\n' % receiver.swift_receiver_build_enabled_by)
    elif cpp_steps:
        cpp_steps(result)


# For a receiver with 'SwiftImplementation': the steps for its Swift dispatch, under the condition its Swift is built with,
# and otherwise the steps for its C++ handlers.
def if_swift_implementation_enabled(receiver, result, swift_steps, cpp_steps):
    condition = receiver.swift_implementation_build_enabled_by
    if not condition:
        swift_steps(result)
        return
    result.append('#if ENABLE(%s)\n' % condition)
    swift_steps(result)
    result.append('#else // ENABLE(%s)\n' % condition)
    cpp_steps(result)
    result.append('#endif // ENABLE(%s)\n' % condition)


# The condition, if any, that the generated Swift of a receiver is built under.
def swift_build_enabled_by(receiver):
    return receiver.swift_receiver_build_enabled_by or receiver.swift_implementation_build_enabled_by


def types_that_must_be_moved():
    return [
        'IPC::ConnectionHandle',
        'IPC::Signal',
        'IPC::StreamServerConnectionHandle',
        'MachSendRight',
        'std::optional<WebKit::SharedVideoFrame>',
        'Vector<WebCore::SharedMemory::Handle>',
        'WebKit::WebGPU::ExternalTextureDescriptor',
        'WebKit::WebGPU::ImageCopyExternalImageVideoSource',
        'WebCore::GraphicsContextGL::ExternalImageSource',
        'WebCore::GraphicsContextGL::ExternalSyncSource',
        'WebCore::ProcessIdentity',
        'std::optional<WebCore::ProcessIdentity>',
        'WebKit::ConsumerSharedCARingBufferHandle',
        'WebKit::GPUProcessConnectionParameters',
        'WebKit::ModelProcessConnectionParameters',
        'WebKit::ImageBufferBackendHandle',
        'std::optional<WebKit::ImageBufferBackendHandle>',
        'WebKit::SandboxExtensionHandle',
        'Vector<WebKit::SandboxExtensionHandle>',
        'std::optional<WebKit::SandboxExtensionHandle>',
        'std::optional<Vector<WebKit::SandboxExtensionHandle>>',
        'WebKit::NetworkSessionCreationParameters',
        'WebKit::FullScreenMediaDetails',
        'WebKit::ImmersiveElementDetails',
        'WebKit::GPUProcessCreationParameters',
        'WebKit::ModelProcessCreationParameters',
        'WebKit::NetworkProcessCreationParameters',
        'WebKit::NetworkResourceLoadParameters',
        'WebKit::PreconnectRequest',
        'WebKit::WebsiteDataStoreParameters',
        'WebKit::GPUProcessSessionParameters',
        'WebKit::GoToBackForwardItemParameters',
        'WebKit::ResourceLoadStatisticsParameters',
        'WebKit::WebPageCreationParameters',
        'WebKit::WebProcessDataStoreParameters',
        'WebKit::MediaDeviceSandboxExtensions',
        'WebKit::WebIDBResult',
        'WebKit::LoadParameters',
        'WebKit::AdditionalFonts',
        'WebKit::DisplayListData',
        'WebCore::ShareableBitmapHandle',
        'WebCore::ShareableResourceHandle',
        'WebCore::ShareableSpatialImage',
        'WebCore::SharedMemory::Handle',
        'WebKit::SharedVideoFrame',
        'WebKit::SharedVideoFrame::Buffer',
        'WebKit::UpdateInfo',
        'WebKit::WebProcessCreationParameters',
        'WebKit::RemoteLayerBackingStoreProperties',
        'WebKit::RemoteSnapshotPrintData',
        'WebModel::ImageAsset',
        'WebModel::UpdateTextureDescriptor',
        'Vector<WebModel::UpdateTextureDescriptor>',
        'Win32Handle',
        'std::optional<MachSendRight>',
        'std::optional<WebCore::ShareableBitmapHandle>',
        'std::optional<WebCore::SharedTimebaseHandle>',
        'std::optional<WebKit::ShareableResource::Handle>',
        'std::optional<WebCore::SharedMemory::Handle>',
        'std::optional<WebKit::SharedVideoFrame::Buffer>',
        'std::optional<Win32Handle>',
        'WebKit::ImageBufferSetPrepareBufferForDisplayOutputData',
        'HashMap<WebKit::ImageBufferSetIdentifier, std::unique_ptr<WebKit::BufferSetBackendHandle>>',
        'WebCore::DMABufBufferAttributes',
        'std::optional<WebCore::DMABufBufferAttributes>',
        'WebCore::DocumentSyncSerializationData',
        'WebCore::FrameTreeSyncSerializationData',
    ]


def split_template_arguments(arguments):
    result = []
    depth = 0
    start = 0
    for index, character in enumerate(arguments):
        if character == '<':
            depth += 1
        elif character == '>':
            depth -= 1
        elif character == ',' and depth == 0:
            result.append(arguments[start:index].strip())
            start = index + 1
    result.append(arguments[start:].strip())
    return result


def type_must_be_moved(type):
    if type in types_that_must_be_moved():
        return True

    variant_match = re.match(r'^Variant<(.*)>$', type)
    if variant_match:
        return any(type_must_be_moved(argument) for argument in split_template_arguments(variant_match.group(1)))

    return False


builtin_types = frozenset([
    'bool',
    'float',
    'double',
    'uint8_t',
    'uint16_t',
    'uint32_t',
    'uint64_t',
    'int8_t',
    'int16_t',
    'int32_t',
    'int64_t',
    'size_t',
    'WebCore::TrackID',
])


def function_parameter_type(type, kind, for_reply=False):
    type = unwrap_if_untrusted(type)

    # Don't use references for built-in types.
    if type in builtin_types:
        return type

    if kind.startswith('enum:'):
        return type

    if type_must_be_moved(type) or for_reply:
        return '%s&&' % type

    return 'const %s&' % type


def function_parameter_requires_suppress_forward_decl(type, kind, for_reply=False):
    type = unwrap_if_untrusted(type)
    return not (
        type in builtin_types or
        kind.startswith('enum:') or
        type in types_that_cannot_be_forward_declared() or
        type_must_be_moved(type)
    )


def arguments_constructor_name(type, name):
    if type_must_be_moved(unwrap_if_untrusted(type)):
        return 'WTF::move(%s)' % name

    return name

def message_to_struct_declaration(receiver, message):
    result = []
    function_parameters = [(function_parameter_type(x.type, x.kind), x.name) for x in message.parameters]
    requires_suppress_forward_decl = [function_parameter_requires_suppress_forward_decl(x.type, x.kind) for x in message.parameters]

    result.append('class %s {\n' % message.name)
    result.append('public:\n')
    result.append('    using Arguments = std::tuple<%s>;\n' % ', '.join([parameter.type for parameter in message.parameters]))
    result.append('\n')
    result.append('    static constexpr IPC::MessageName name() { return IPC::MessageName::%s_%s; }\n' % (receiver.name, message.name))
    result.append('    static constexpr bool isSync = %s;\n' % ('false', 'true')[message.reply_parameters is not None and message.has_attribute(SYNCHRONOUS_ATTRIBUTE)])
    result.append('    static constexpr bool canDispatchOutOfOrder = %s;\n' % ('false', 'true')[message.has_attribute(CAN_DISPATCH_OUT_OF_ORDER_ATTRIBUTE)])
    result.append('    static constexpr bool replyCanDispatchOutOfOrder = %s;\n' % ('false', 'true')[message.reply_parameters is not None and message.has_attribute(REPLY_CAN_DISPATCH_OUT_OF_ORDER_ATTRIBUTE)])
    result.append(f'    static constexpr bool deferSendingIfSuspended = {"true" if message.coalescing_key_indices is not None else "false"};\n')
    if receiver.has_attribute(STREAM_ATTRIBUTE):
        result.append('    static constexpr bool isStreamEncodable = %s;\n' % ('true', 'false')[message.has_attribute(NOT_STREAM_ENCODABLE_ATTRIBUTE)])
        if message.reply_parameters is not None:
            result.append('    static constexpr bool isReplyStreamEncodable = %s;\n' % ('true', 'false')[message.has_attribute(NOT_STREAM_ENCODABLE_REPLY_ATTRIBUTE)])
            if message.has_attribute(STREAM_BATCHED_ATTRIBUTE):
                sys.stderr.write("Error: %s::%s has a reply but is marked as batched. Messages with replies are intended to be sent without latency.\n" % (receiver.name, message.name))
                sys.exit(1)
        result.append('    static constexpr bool isStreamBatched = %s;\n' % ('false', 'true')[message.has_attribute(STREAM_BATCHED_ATTRIBUTE)])

    result.append('\n')
    if message.reply_parameters != None:
        if not message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
            result.append('    static IPC::MessageName asyncMessageReplyName() { return IPC::MessageName::%s_%sReply; }\n' % (receiver.name, message.name))
        if message.has_attribute(MAINTHREADCALLBACK_ATTRIBUTE):
            result.append('    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::MainThread;\n')
        elif message.has_attribute(ANYTHREADCALLBACK_ATTRIBUTE):
            result.append('    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::AnyThread;\n')
        else:
            result.append('    static constexpr auto callbackThread = WTF::CompletionHandlerCallThread::ConstructionThread;\n')
        result.append('    using ReplyArguments = std::tuple<%s>;\n' % ', '.join([parameter.type for parameter in message.reply_parameters]))
        result.append('    using Reply = CompletionHandler<void(%s)>;\n' % ', '.join([function_parameter_type(x.type, x.kind, True) for x in message.reply_parameters]))
        if not message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
            if len(message.reply_parameters) == 0:
                result.append('    using Promise = WTF::NativePromise<void, IPC::Error>;\n')
            elif len(message.reply_parameters) == 1:
                result.append('    using Promise = WTF::NativePromise<%s, IPC::Error>;\n' % message.reply_parameters[0].type)
            else:
                result.append('    using Promise = WTF::NativePromise<std::tuple<%s>, IPC::Error>;\n' % ', '.join([parameter.type for parameter in message.reply_parameters]))

    result.append('    %s%s(%s)\n' % (len(message.parameters) == 1 and 'explicit ' or '', message.name, ', '.join([' '.join(x) for x in function_parameters])))
    for i in range(len(message.parameters)):
        parameter = message.parameters[i]
        result.append('        %s m_%s(%s)\n' % (',' if i else ':', parameter.name, arguments_constructor_name(parameter.type, parameter.name)))
    result.append('    {\n')
    result += generate_dispatched_for_x(receiver.receiver_dispatched_from, spacing='        ')
    result.append('    }\n\n')

    if message.coalescing_key_indices is not None:
        if message.coalescing_key_indices:
            result.append('    void encodeCoalescingKey(IPC::Encoder& encoder) const\n')
            result.append('    {\n')
            for i in message.coalescing_key_indices:
                result.append('        ')
                if requires_suppress_forward_decl[i]:
                    result.append('SUPPRESS_FORWARD_DECL_ARG ')
                result.append('encoder << m_%s;\n' % message.parameters[i].name)
        else:
            result.append('    void encodeCoalescingKey(IPC::Encoder&) const\n')
            result.append('    {\n')
        result.append('    }\n')
        result.append('\n')

    result.append('    template<typename Encoder>\n')
    result.append('    void encode(Encoder& encoder)\n')
    result.append('    {\n')
    for i in range(len(message.parameters)):
        parameter = message.parameters[i]
        if message.is_async_reply:
            # Extract original message name (remove 'Reply' suffix)
            original_message_name = message.name[:-5] if message.name.endswith('Reply') else message.name
            if not opaque_ipc_types.reply_webcontent_dispatchable(receiver.name, original_message_name, parameter.name, unwrap_if_untrusted(parameter.type)):
                result.append('        ASSERT(!isInWebProcess());\n')
        else:
            if not opaque_ipc_types.webcontent_dispatchable(receiver.name, message.name, parameter.name, unwrap_if_untrusted(parameter.type)):
                result.append('        ASSERT(!isInWebProcess());\n')
        result.append('        ')
        if requires_suppress_forward_decl[i]:
            result.append('SUPPRESS_FORWARD_DECL_ARG ')
        if type_must_be_moved(unwrap_if_untrusted(parameter.type)):
            result.append('encoder << WTF::move(m_%s);\n' % parameter.name)
        else:
            result.append('encoder << m_%s;\n' % parameter.name)
    result.append('    }\n')
    result.append('\n')
    result.append('private:\n')
    for i in range(len(function_parameters)):
        parameter = function_parameters[i]
        result.append('    ')
        if requires_suppress_forward_decl[i]:
            result.append('SUPPRESS_FORWARD_DECL_MEMBER ')
        result.append('%s m_%s;\n' % parameter)
    result.append('};\n')
    return surround_in_condition(''.join(result), message.condition)


# Swift can't make a Ref or a RefPtr: a CxxSenders function takes their object by reference or pointer.
def cxx_sender_parameter(parameter):
    match = re.match(r'^(Ref|RefPtr)<(.+)>$', parameter.type)
    if match:
        return '%s%s %s' % (match.group(2), '&' if match.group(1) == 'Ref' else '*', parameter.name)
    return '%s %s' % (function_parameter_type(parameter.type, parameter.kind), parameter.name)


def cxx_sender_argument(parameter):
    match = re.match(r'^(Ref|RefPtr)<(.+)>$', parameter.type)
    if match:
        return '%s { %s }' % (match.group(1), parameter.name)
    return parameter.name


# For a receiver with 'CxxSenders': a function for each message without a reply whose arguments C++ needn't move, which
# sends it on the connection, for Swift, which can't name the message classes or call Connection::send().
def generate_cxx_senders(receiver):
    result = []
    if receiver.cxx_senders_enabled_by:
        result.append('#if ENABLE(%s)\n' % receiver.cxx_senders_enabled_by)
    for message in receiver.messages:
        if message.reply_parameters is not None or message.is_async_reply:
            continue
        if any(type_must_be_moved(unwrap_if_untrusted(parameter.type)) for parameter in message.parameters):
            continue
        parameters = ['IPC::Connection& connection', 'uint64_t destinationID'] + [cxx_sender_parameter(x) for x in message.parameters]
        sender = []
        sender.append('inline void send%s(%s)\n' % (message.name, ', '.join(parameters)))
        sender.append('{\n')
        sender.append('    connection.send(%s(%s), destinationID);\n' % (message.name, ', '.join([cxx_sender_argument(x) for x in message.parameters])))
        sender.append('}\n')
        result.append(surround_in_condition(''.join(sender), message.condition))
        result.append('\n')
    if receiver.cxx_senders_enabled_by:
        result.append('#endif\n')
    return result


def cxx_stream_sender_parameter(parameter):
    type = unwrap_if_untrusted(parameter.type)
    if type_must_be_moved(type):
        return '%s %s' % (type, parameter.name)
    return cxx_sender_parameter(parameter)


def cxx_stream_sender_argument(parameter):
    if type_must_be_moved(unwrap_if_untrusted(parameter.type)):
        return 'WTF::move(%s)' % parameter.name
    return cxx_sender_argument(parameter)


# 'CxxStreamSenders=DestinationType': for Swift, a function per message that sends it on the stream connection.
def generate_cxx_stream_senders(receiver):
    result = []
    for message in receiver.messages:
        if not has_cxx_stream_sender(message):
            continue
        is_sync = message.reply_parameters is not None
        parameters = ['IPC::StreamClientConnection& connection', '%s destinationID' % receiver.cxx_stream_senders_destination] + [cxx_stream_sender_parameter(x) for x in message.parameters]
        constructed = '%s(%s)' % (message.name, ', '.join([cxx_stream_sender_argument(x) for x in message.parameters]))
        sender = []
        if not is_sync:
            sender.append('inline IPC::Error send%s(%s)\n' % (message.name, ', '.join(parameters)))
            sender.append('{\n')
            sender.append('    return connection.send(%s, destinationID);\n' % constructed)
            sender.append('}\n')
        else:
            # ~Sendable: a reply value may hold a String or a Ref, whose count is not atomic.
            sender.append('struct __attribute__((swift_attr("~Sendable"))) %sResult {\n' % message.name)
            sender.append('    bool succeeded { false };\n')
            for parameter in message.reply_parameters:
                sender.append('    %s %s { };\n' % (parameter.type, parameter.name))
            sender.append('};\n')
            sender.append('\n')
            sender.append('inline %sResult send%s(%s)\n' % (message.name, message.name, ', '.join(parameters)))
            sender.append('{\n')
            if not message.reply_parameters:
                sender.append('    return { connection.sendSync(%s, destinationID).succeeded() };\n' % constructed)
            else:
                sender.append('    auto sendResult = connection.sendSync(%s, destinationID);\n' % constructed)
                sender.append('    if (!sendResult.succeeded())\n')
                sender.append('        return { };\n')
                sender.append('    auto reply = sendResult.takeReply();\n')
                sender.append('    return { true, %s };\n' % ', '.join(['WTF::move(std::get<%d>(reply))' % i for i in range(len(message.reply_parameters))]))
            sender.append('}\n')
        result.append(surround_in_condition(''.join(sender), message.condition))
        result.append('\n')
    return result


def atomic_object_identifier(type):
    # FIXME: This can be derived from *.serialization.in files.
    atomic_object_identifiers = [
        'WebCore::FileSystemHandleIdentifier',
        'WebCore::FileSystemSyncAccessHandleIdentifier',
        'WebCore::FileSystemWritableFileStreamIdentifier',
        'WebCore::IDBDatabaseConnectionIdentifier',
        'WebCore::IDBIndexIdentifier',
        'WebCore::IDBObjectStoreIdentifierType',
        'WebCore::IDBObjectStoreIdentifier',
        'WebCore::LibWebRTCSocketIdentifier',
        'WebCore::PendingStreamIdentifier',
        'WebCore::RenderingResourceIdentifier',
        'WebCore::ResourceLoaderIdentifier',
        'WebCore::SamplesRendererTrackIdentifier',
        'WebCore::ServiceWorkerIdentifier',
        'WebCore::ServiceWorkerJobIdentifier',
        'WebCore::ServiceWorkerRegistrationIdentifier',
        'WebCore::WebSocketIdentifier',
        'WebKit::WebModelIdentifier',
        'WebKit::GPUProcessConnectionIdentifier',
        'WebKit::LibWebRTCResolverIdentifier',
        'WebKit::LogStreamIdentifier',
        'WebKit::QuotaIncreaseRequestIdentifier',
        'WebKit::RemoteRenderingBackendIdentifier',
        'WebKit::RemoteGraphicsContextIdentifier',
        'WebKit::RemoteGradientIdentifier',
        'WebKit::RemoteFreeformGradientIdentifier',
        'WebKit::RemoteMeshGradientIdentifier',
        'WebKit::RemoteDisplayListIdentifier',
        'WebKit::RemoteDisplayListRecorderIdentifier',
        'WebKit::RemoteMediaResourceIdentifier',
        'WebKit::RemotePathImplIdentifier',
        'WebKit::RemoteSerializedImageBufferIdentifier',
        'WebKit::RemoteSnapshotRecorderIdentifier',
        'WebKit::RemoteVideoFrameIdentifier',
        'WebKit::RendererBufferIdentifier',
        'WebKit::StorageAreaIdentifier',
        'WebKit::WebGPUIdentifier',
        'WebKit::WebGPUAdapterIdentifier',
        'WebKit::WebGPUBindGroupIdentifier',
        'WebKit::WebGPUBindGroupLayoutIdentifier',
        'WebKit::WebGPUBufferIdentifier',
        'WebKit::WebGPUCommandBufferIdentifier',
        'WebKit::WebGPUCommandEncoderIdentifier',
        'WebKit::WebGPUCompositorIntegrationIdentifier',
        'WebKit::WebGPUComputePassEncoderIdentifier',
        'WebKit::WebGPUComputePipelineIdentifier',
        'WebKit::WebGPUDeviceIdentifier',
        'WebKit::WebGPUExternalTextureIdentifier',
        'WebKit::WebGPUPipelineLayoutIdentifier',
        'WebKit::WebGPUPresentationContextIdentifier',
        'WebKit::WebGPUQuerySetIdentifier',
        'WebKit::WebGPUQueueIdentifier',
        'WebKit::WebGPURenderBundleIdentifier',
        'WebKit::WebGPURenderBundleEncoderIdentifier',
        'WebKit::WebGPURenderPassEncoderIdentifier',
        'WebKit::WebGPURenderPipelineIdentifier',
        'WebKit::WebGPUSamplerIdentifier',
        'WebKit::WebGPUShaderModuleIdentifier',
        'WebKit::WebGPUTextureIdentifier',
        'WebKit::WebGPUTextureViewIdentifier',
        'WebKit::WebGPUXRBindingIdentifier',
        'WebKit::WebGPUXRProjectionLayerIdentifier',
        'WebKit::WebGPUXRSubImageIdentifier',
        'WebKit::WebGPUXRViewIdentifier',
        'WebKit::RemoteGPUIdentifier',
        'WebKit::RemoteRenderingBackendIdentifier',
        'WebKit::RemoteGraphicsContextGLIdentifier',
        'WebKit::VideoEncoderIdentifier',
        'WebKit::VideoDecoderIdentifier',
    ]
    if type in atomic_object_identifiers:
        return 'Atomic'
    return ''

def forward_declaration(namespace, kind_and_type):
    kind, type = kind_and_type

    qualified_name = '%s::%s' % (namespace, type)
    if kind == 'struct':
        return 'struct %s' % type
    elif kind.startswith('enum:'):
        return 'enum class %s : %s' % (type, kind[5:])
    elif qualified_name in serialized_identifiers():
        return 'struct ' + type + 'Type;\nusing ' + type + ' = ' + atomic_object_identifier(qualified_name) + 'ObjectIdentifier<' + type + 'Type>'
    elif qualified_name in serialized_identifiers():
        return 'struct ' + type + 'Type;\nusing ' + type + ' = ' + atomic_object_identifier(qualified_name) + 'ObjectIdentifier<' + type + 'Type>'
    else:
        return 'class %s' % type


def forward_declarations_for_namespace(namespace, kind_and_types):
    result = []
    if namespace != '':
        result.append('namespace %s {\n' % namespace)
    result += ['%s;\n' % forward_declaration(namespace, x) for x in sorted(kind_and_types)]
    if namespace != '':
        result.append('}\n')
    return ''.join(result)


# When updating this list, run "make -C Source/WebKit/Scripts/webkit/tests" to keep the webkitpy tests passing.
def serialized_identifiers():
    # FIXME: This can be derived from *.serialization.in files.
    return [
        'IPC::AsyncReplyID',
        'WebCore::AgentClusterIdentifier',
        'WebCore::AttributedStringTextListID',
        'WebCore::AttributedStringTextTableBlockID',
        'WebCore::AttributedStringTextTableID',
        'WebCore::BackForwardFrameItemIdentifierID',
        'WebCore::BackForwardItemIdentifierID',
        'WebCore::BackgroundFetchRecordIdentifier',
        'WebCore::BrowsingContextGroupIdentifier',
        'WebCore::DOMCacheIdentifierID',
        'WebCore::DebuggerPauseSessionIdentifier',
        'WebCore::DictationContext',
        'WebCore::NodeIdentifier',
        'WebCore::DeferredFetchIdentifier',
        'WebCore::FetchIdentifier',
        'WebCore::FileSystemHandleIdentifier',
        'WebCore::FileSystemSyncAccessHandleIdentifier',
        'WebCore::FileSystemWritableFileStreamIdentifier',
        'WebCore::FrameIdentifier',
        'WebCore::IDBIndexIdentifier',
        'WebCore::IDBObjectStoreIdentifier',
        'WebCore::ImageDecoderIdentifier',
        'WebCore::InbandGenericCueIdentifier',
        'WebCore::LayerHostingContextIdentifier',
        'WebCore::LibWebRTCSocketIdentifier',
        'WebCore::MediaKeySystemRequestIdentifier',
        'WebCore::MediaPlayerClientIdentifier',
        'WebCore::MediaPlayerIdentifier',
        'WebCore::MediaSessionGroupIdentifier',
        'WebCore::MediaSessionIdentifier',
        'WebCore::ModelPlayerIdentifier',
        'WebCore::MediaUniqueIdentifier',
        'WebCore::NavigationIdentifierID',
        'WebCore::OpaqueOriginIdentifier',
        'WebCore::PendingNavigateEventIdentifier',
        'WebCore::PageIdentifier',
        'WebCore::PlaceholderFrameIdentifier',
        'WebCore::PlatformLayerIdentifierID',
        'WebCore::PlaybackTargetClientContextID',
        'WebCore::NonSerializedDataIdentifier',
        'WebCore::PendingStreamIdentifier',
        'WebCore::PortIdentifier',
        'WebCore::ProcessIdentifier',
        'WebCore::PushSubscriptionIdentifier',
        'WebCore::RTCDataChannelLocalIdentifier',
        'WebCore::RealtimeMediaSourceIdentifier',
        'WebCore::RenderingResourceIdentifier',
        'WebCore::ResourceLoaderIdentifier',
        'WebCore::SWServerConnectionIdentifier',
        'WebCore::SamplesRendererTrackIdentifier',
        'WebCore::ScrollingNodeIdentifier',
        'WebCore::ScrollRequestIdentifier',
        'WebCore::ServiceWorkerIdentifier',
        'WebCore::ServiceWorkerJobIdentifier',
        'WebCore::ServiceWorkerRegistrationIdentifier',
        'WebCore::SharedWorkerIdentifier',
        'WebCore::SharedWorkerObjectIdentifierID',
        'WebCore::SleepDisablerIdentifier',
        'WebCore::SpeechRecognitionConnectionClientIdentifier',
        'WebCore::TextCheckingRequestIdentifier',
        'WebCore::TextManipulationItemIdentifier',
        'WebCore::TextManipulationTokenIdentifier',
        'WebCore::TimelineIdentifier',
        'WebCore::IDBDatabaseConnectionIdentifier',
        'WebCore::IDBResourceObjectIdentifier',
        'WebCore::UserGestureTokenIdentifierID',
        'WebCore::UserMediaRequestIdentifier',
        'WebCore::WebLockIdentifierID',
        'WebCore::WebProcessJSHandleIdentifier',
        'WebCore::WebSocketIdentifier',
        'WebCore::WebTransportSendGroupIdentifier',
        'WebCore::WebTransportStreamIdentifier',
        'WebCore::WindowIdentifier',
        'WebCore::XRHitTestSourceIdentifier',
        'WebKit::AudioMediaStreamTrackRendererInternalUnitIdentifier',
        'WebKit::AuthenticationChallengeIdentifier',
        'WebKit::WebModelIdentifier',
        'WebKit::DataTaskIdentifier',
        'WebKit::DisplayLinkObserverID',
        'WebKit::DownloadID',
        'WebKit::DrawingAreaIdentifier',
        'WebKit::GeolocationIdentifier',
        'WebKit::GPUProcessConnectionIdentifier',
        'WebKit::ImageBufferSetIdentifier',
        'WebKit::RemoteGraphicsContextGLIdentifier',
        'WebKit::IPCConnectionTesterIdentifier',
        'WebKit::IPCStreamTesterIdentifier',
        'WebKit::JSObjectID',
        'WebKit::LegacyCustomProtocolID',
        'WebKit::LibWebRTCResolverIdentifier',
        'WebKit::LogStreamIdentifier',
        'WebKit::MarkSurfacesAsVolatileRequestIdentifier',
        'WebKit::MessageBatchIdentifier',
        'WebKit::NetworkResourceLoadIdentifier',
        'WebKit::NonProcessQualifiedContentWorldIdentifier',
        'WebKit::NonProcessQualifiedRealmIdentifier',
        'WebKit::PDFPluginIdentifier',
        'WebKit::PageGroupIdentifier',
        'WebKit::PolicyListenerIdentifier',
        'WebKit::QuotaIncreaseRequestIdentifier',
        'WebKit::RemoteAudioDestinationIdentifier',
        'WebKit::RemoteAudioHardwareListenerIdentifier',
        'WebKit::RemoteAudioVideoRendererIdentifier',
        'WebKit::RemoteCDMIdentifier',
        'WebKit::RemoteCDMInstanceIdentifier',
        'WebKit::RemoteCDMInstanceSessionIdentifier',
        'WebKit::RemoteGraphicsContextIdentifier',
        'WebKit::RemoteGPUIdentifier',
        'WebKit::RemoteGradientIdentifier',
        'WebKit::RemoteFreeformGradientIdentifier',
        'WebKit::RemoteMeshGradientIdentifier',
        'WebKit::RemoteDisplayListIdentifier',
        'WebKit::RemoteDisplayListRecorderIdentifier',
        'WebKit::RemoteLegacyCDMIdentifier',
        'WebKit::RemoteLegacyCDMSessionIdentifier',
        'WebKit::RemoteMediaResourceIdentifier',
        'WebKit::RemoteMediaResourceLoaderIdentifier',
        'WebKit::RemotePathImplIdentifier',
        'WebKit::RemoteRemoteCommandListenerIdentifier',
        'WebKit::RemoteSerializedImageBufferIdentifier',
        'WebKit::RemoteSnapshotRecorderIdentifier',
        'WebKit::RemoteVideoFrameIdentifier',
        'WebKit::RemoteRenderingBackendIdentifier',
        'WebKit::RendererBufferIdentifier',
        'WebKit::RenderingUpdateID',
        'WebKit::RetrieveRecordResponseBodyCallbackIdentifier',
        'WebKit::SampleBufferDisplayLayerIdentifier',
        'WebKit::ScriptMessageHandlerIdentifier',
        'WebKit::ShapeDetectionIdentifier',
        'WebKit::StorageAreaIdentifier',
        'WebKit::StorageAreaImplIdentifier',
        'WebKit::StorageAreaMapIdentifier',
        'WebKit::StorageNamespaceIdentifier',
        'WebKit::TapIdentifier',
        'WebKit::TextCheckerRequestID',
        'WebKit::UserContentControllerIdentifier',
        'WebKit::UserScriptIdentifier',
        'WebKit::UserStyleSheetIdentifier',
        'WebKit::VideoDecoderIdentifier',
        'WebKit::VideoEncoderIdentifier',
        'WebKit::VisitedLinkTableIdentifier',
        'WebKit::WebExtensionContextIdentifier',
        'WebKit::WebExtensionControllerIdentifier',
        'WebKit::WebExtensionFrameIdentifier',
        'WebKit::WebExtensionPortChannelIdentifier',
        'WebKit::WebExtensionTabIdentifier',
        'WebKit::WebExtensionWindowIdentifier',
        'WebKit::WebGPUAdapterIdentifier',
        'WebKit::WebGPUBindGroupIdentifier',
        'WebKit::WebGPUBindGroupLayoutIdentifier',
        'WebKit::WebGPUBufferIdentifier',
        'WebKit::WebGPUCommandBufferIdentifier',
        'WebKit::WebGPUCommandEncoderIdentifier',
        'WebKit::WebGPUCompositorIntegrationIdentifier',
        'WebKit::WebGPUComputePassEncoderIdentifier',
        'WebKit::WebGPUComputePipelineIdentifier',
        'WebKit::WebGPUDeviceIdentifier',
        'WebKit::WebGPUExternalTextureIdentifier',
        'WebKit::WebGPUIdentifier',
        'WebKit::WebGPUPipelineLayoutIdentifier',
        'WebKit::WebGPUPresentationContextIdentifier',
        'WebKit::WebGPUQuerySetIdentifier',
        'WebKit::WebGPUQueueIdentifier',
        'WebKit::WebGPURenderBundleEncoderIdentifier',
        'WebKit::WebGPURenderBundleIdentifier',
        'WebKit::WebGPURenderPassEncoderIdentifier',
        'WebKit::WebGPURenderPipelineIdentifier',
        'WebKit::WebGPUSamplerIdentifier',
        'WebKit::WebGPUShaderModuleIdentifier',
        'WebKit::WebGPUTextureIdentifier',
        'WebKit::WebGPUTextureViewIdentifier',
        'WebKit::WebGPUXRBindingIdentifier',
        'WebKit::WebGPUXRProjectionLayerIdentifier',
        'WebKit::WebGPUXRSubImageIdentifier',
        'WebKit::WebGPUXRViewIdentifier',
        'WebKit::WebPageProxyIdentifier',
        'WebKit::WebTransportSessionIdentifier',
        'WebKit::WebURLSchemeHandlerIdentifier',
        'WebKit::WebUndoStepID',
        'WebKit::XRDeviceIdentifier',
    ]


def types_that_cannot_be_forward_declared():
    return frozenset([
        'CVPixelBufferRef',
        'GCGLint',
        'GenericPromise::Result',
        'IPC::AsyncReplyID',
        'IPC::FontReference',
        'IPC::Semaphore',
        'IPC::Signal',
        'Inspector::ExtensionAppearance',
        'Inspector::ExtensionTabID',
        'Inspector::FrameResource',
        'Inspector::FrameResourceData',
        'Inspector::InitiatorData',
        'Inspector::InspectorURLPattern',
        'Inspector::InterceptPattern',
        'Inspector::NetworkInterceptOwner',
        'Inspector::NetworkInterception',
        'Inspector::NetworkInterceptionAction',
        'Inspector::NetworkInterceptionErrorType',
        'Inspector::NetworkInterceptionPhase',
        'Inspector::NetworkInterceptionResolution',
        'Inspector::RequestExtras',
        'Inspector::ResourceType',
        'Inspector::SearchMatch',
        'Inspector::SearchResult',
        'MachSendRight',
        'MediaTime',
        'WebCore::NowPlayingCandidateState',
        'PlatformXR::AnchorIdentifier',
        'PlatformXR::CompositionLayerType',
        'PlatformXR::DeviceLayer',
        'PlatformXR::ReferenceSpaceType',
        'PlatformXR::HitTestOptions',
        'PlatformXR::HitTestSource',
        'PlatformXR::LayerHandle',
        'PlatformXR::LayerLayout',
        'PlatformXR::Pose',
        'PlatformXR::LayerUpdateMode',
        'PlatformXR::SessionFeature',
        'PlatformXR::SessionMode',
        'PlatformXR::TransientInputHitTestOptions',
        'PlatformXR::TransientInputHitTestSource',
        'PlatformXR::VisibilityState',
        'String',
        'WebCore::BackForwardFrameItemIdentifier',
        'WebCore::BackForwardItemIdentifier',
        'WebCore::ColorSpace',
        'WebCore::ControlStyle',
        'WebCore::DOMCacheIdentifier',
        'WebCore::DOMCacheEngine::CacheIdentifierOrError',
        'WebCore::DOMCacheEngine::RemoveCacheIdentifierOrError',
        'WebCore::DiagnosticLoggingDomain',
        'WebCore::DictationContext',
        'WebCore::DragApplicationFlags',
        'WebCore::DragEventTargetData',
        'WebCore::FetchOptionsDestination',
        'WebCore::FileSystemHandleGlobalIdentifier',
        'WebCore::FloatBoxExtent',
        'WebCore::GCGLExtension',
        'WebCore::GlyphBufferAdvance',
        'WebCore::GlyphBufferGlyph',
        'WebCore::GraphicsContextGL::ExternalImageSource',
        'WebCore::GraphicsContextGL::ExternalSyncSource',
        'WebCore::GraphicsContextGLAttributes',
        'WebCore::GraphicsStyle',
        'WebCore::HostingContext',
        'WebCore::IDBKeyPath',
        'WebCore::IntDegrees',
        'WebCore::InteractiveModelElementHitTestResult',
        'WebCore::IndexIDToIndexKeyMap',
        'WebCore::JSHandleIdentifier',
        'WebCore::MediaAccessDenialReason',
        'WebCore::MediaPlayerPitchCorrectionAlgorithm',
        'WebCore::MediaSessionRestriction',
        'WebCore::MediaSessionRestrictions',
        'WebCore::ModalContainerControlType',
        'WebCore::NativeImageReference',
        'WebCore::NavigationIdentifier',
        'WebCore::NotificationPayload',
        'WebCore::PathArc',
        'WebCore::PathArcColorThickness',
        'WebCore::PathClosedArc',
        'WebCore::PathDataBezierCurve',
        'WebCore::PathDataLine',
        'WebCore::PathDataLineColorThickness',
        'WebCore::PathDataQuadCurve',
        'WebCore::PatternParameters',
        'WebCore::ImageBufferTransferIdentifier',
        'WebCore::PlaceholderFrameIdentifier',
        'WebCore::PlaceholderRenderingContextIdentifier',
        'WebCore::RemotePlaceholderRenderingContextIdentifier',
        'WebCore::PlatformLayerIdentifier',
        'WebCore::PlatformMediaError',
        'WebCore::PlaybackTargetClientContextIdentifier',
        'WebCore::PointerID',
        'WebCore::QualifiedMediaSessionIdentifier',
        'WebCore::QualifiedPageIdentifier',
        'WebCore::RTCDataChannelIdentifier',
        'WebCore::ReferrerPolicy',
        'WebCore::RenderingMode',
        'WebCore::RenderingPurpose',
        'WebCore::SandboxFlags',
        'WebCore::ScriptExecutionContextIdentifier',
        'WebCore::ScopedResourceLoaderIdentifier',
        'WebCore::ScrollingNodeID',
        'WebCore::ServiceWorkerOrClientData',
        'WebCore::ServiceWorkerOrClientIdentifier',
        'WebCore::SharedStringHash',
        'WebCore::SharedWorkerObjectIdentifier',
        'WebCore::SourceBufferAppendMode',
        'WebCore::StorageType',
        'WebCore::TextDrawingModeFlags',
        'WebCore::TrackID',
        'WebCore::TransferredMessagePort',
        'WebCore::UnvalidatedDigitalCredentialRequest',
        'WebCore::UserGestureTokenIdentifier',
        'WebCore::WebLockIdentifier',
        'WebKit::ActivityStateChangeID',
        'WebKit::ContentWorldIdentifier',
        'WebKit::DisplayLinkObserverID',
        'WebKit::DisplayListRecorderFlushIdentifier',
        'WebKit::DragOperationResult',
        'WebKit::EditorStateIdentifier',
        'WebCore::FileSystemHandleInfo',
        'WebKit::FileSystemStorageError',
        'WebKit::FileSystemSyncAccessHandleInfo',
        'WebKit::FocusedElementInformation',
        'WebKit::GPUProcessConnectionInfo',
        'WebKit::IPCTesterChoice',
        'WebKit::IPCTesterColor',
        'WebKit::IPCTesterVariant',
        'WebKit::ImageBufferSetIdentifier',
        'WebKit::ImmersiveElementDetails',
        'WebKit::LayerHostingContextID',
        'WebKit::LegacyCustomProtocolID',
        'WebKit::PlaybackSessionContextIdentifier',
        'WebKit::RealmIdentifier',
        'WebKit::RemoteMediaResourceLoaderIdentifier',
        'WebKit::RemoteNativeImageReadReference',
        'WebKit::RemoteNativeImageReference',
        'WebKit::RemoteNativeImageWriteReference',
        'WebKit::RemoteSnapshotIdentifier',
        'WebKit::RemoteVideoFrameReadReference',
        'WebKit::RemoteVideoFrameReference',
        'WebKit::RemoteVideoFrameWriteReference',
        'WebKit::RendererBufferIdentifier',
        'WebKit::RenderingUpdateID',
        'WebKit::TextCheckerRequestID',
        'WebKit::TransactionID',
        'WebKit::WCContentBufferIdentifier',
        'WebKit::WCLayerTreeHostIdentifier',
        'WebKit::WebExtensionActionClickBehavior',
        'WebKit::WebExtensionBookmarkChanges',
        'WebKit::WebExtensionBookmarkParameters',
        'WebKit::WebExtensionCommandParameters',
        'WebKit::WebExtensionContentWorldType',
        'WebKit::WebExtensionDataType',
        'WebKit::WebExtensionEventListenerType',
        'WebKit::WebExtensionFrameParameters',
        'WebKit::WebExtensionMenuItemContextParameters',
        'WebKit::WebExtensionMenuItemParameters',
        'WebKit::WebExtensionRegisteredScriptParameters',
        'WebKit::WebExtensionScriptInjectionParameters',
        'WebKit::WebExtensionScriptInjectionResultParameters',
        'WebKit::WebExtensionSidebarSide',
        'WebKit::WebExtensionStorageAccessLevel',
        'WebKit::WebExtensionTabParameters',
        'WebKit::WebExtensionTabQueryParameters',
        'WebKit::WebExtensionWindowParameters',
        'WebKit::WebTransportSessionIdentifier',
        'WebKit::WebUndoStepID',
        'WebKit::XRDeviceIdentifier',
        'WTF::SystemMemoryPressureStatus',
    ] + types_that_must_be_moved())


def conditions_for_header(header):
    conditions = {
        '"AvailableInputDevices.h"': ["PLATFORM(GTK)", "PLATFORM(WPE)"],
        '"CoreIPCAuditToken.h"': ["HAVE(AUDIT_TOKEN)"],
        '"DataDetectionResult.h"': ["PLATFORM(COCOA)"],
        '"DynamicViewportSizeUpdate.h"': ["PLATFORM(IOS_FAMILY)"],
        '"RendererBufferFormat.h"': ["PLATFORM(GTK)", "PLATFORM(WPE)"],
        '"RendererBufferIdentifier.h"': ["PLATFORM(GTK)", "PLATFORM(WPE)"],
        '"GestureTypes.h"': ["PLATFORM(COCOA)"],
        '"InputMethodState.h"': ["PLATFORM(GTK)", "PLATFORM(WPE)"],
        '"MediaPlaybackTargetContextSerialized.h"': ["ENABLE(WIRELESS_PLAYBACK_TARGET)"],
        '"MediaPlayerPrivateRemote.h"': ["ENABLE(GPU_PROCESS) && ENABLE(VIDEO)"],
        '"RemoteAudioSessionIdentifier.h"': ["ENABLE(GPU_PROCESS) && USE(AUDIO_SESSION)"],
        '"RemoteAudioVideoRendererIdentifier.h"': ["ENABLE(VIDEO)"],
        '"RemoteCDMIdentifier.h"': ["ENABLE(GPU_PROCESS) && ENABLE(ENCRYPTED_MEDIA)"],
        '"RemoteCDMInstanceIdentifier.h"': ["ENABLE(GPU_PROCESS) && ENABLE(ENCRYPTED_MEDIA)"],
        '"RemoteCDMInstanceSessionIdentifier.h"': ["ENABLE(GPU_PROCESS) && ENABLE(ENCRYPTED_MEDIA)"],
        '"RemoteLegacyCDMIdentifier.h"': ["ENABLE(GPU_PROCESS) && ENABLE(LEGACY_ENCRYPTED_MEDIA)"],
        '"RemoteLegacyCDMSessionIdentifier.h"': ["ENABLE(GPU_PROCESS) && ENABLE(LEGACY_ENCRYPTED_MEDIA)"],
        '"RemoteMediaResourceLoaderIdentifier.h"': ["ENABLE(GPU_PROCESS) && ENABLE(VIDEO)"],
        '"RevealItem.h"': ["ENABLE(REVEAL)"],
        '"SoupCookiePersistentStorageType.h"': ["USE(SOUP)"],
        '"SharedCARingBuffer.h"': ["PLATFORM(COCOA)"],
        '"UserMessage.h"': ["USE(GLIB)"],
        '"WCContentBufferIdentifier.h"': ["USE(GRAPHICS_LAYER_WC)"],
        '"WCLayerTreeHostIdentifier.h"': ["USE(GRAPHICS_LAYER_WC)"],
        '<WebCore/AttributedString.h>': ["PLATFORM(COCOA)", ],
        '<WebCore/CVUtilities.h>': ["PLATFORM(COCOA)", ],
        '<WebCore/CurlProxySettings.h>': ["USE(CURL)"],
        '<WebCore/DMABufBufferAttributes.h>': ["PLATFORM(GTK)", "PLATFORM(WPE)"],
        '<WebCore/DataDetectorType.h>': ["ENABLE(DATA_DETECTION)"],
        '<WebCore/DynamicContentScalingDisplayList.h>': ["ENABLE(RE_DYNAMIC_CONTENT_SCALING)"],
        '<WebCore/ImageUtilities.h>': ["PLATFORM(COCOA)"],
        '<WebCore/MediaPlaybackTarget.h>': ["ENABLE(WIRELESS_PLAYBACK_TARGET)"],
        '<WebCore/ModelPlayerIdentifier.h>': ["ENABLE(MODEL_PROCESS)"],
        '<WebCore/PlaybackTargetClientContextIdentifier.h>': ["ENABLE(WIRELESS_PLAYBACK_TARGET)"],
        '<WebCore/SoupNetworkProxySettings.h>': ["USE(SOUP)"],
        '<WebCore/SelectionData.h>': ["PLATFORM(GTK)", "PLATFORM(WPE)"],
        '<WebCore/TimelineIdentifier.h>': ["ENABLE(THREADED_ANIMATIONS)"],
        '<WebCore/VideoFrameCV.h>': ["PLATFORM(COCOA)", ],
    }
    if not header in conditions:
        return None
    return conditions[header]


def forward_declarations_and_headers(receiver):
    types_by_namespace = collections.defaultdict(set)

    headers = set([
        '"ArgumentCoders.h"',
        '"Connection.h"',
        '"MessageNames.h"',
        '<wtf/Forward.h>',
        '<wtf/RuntimeApplicationChecks.h>',
        '<wtf/ThreadSafeRefCounted.h>',
    ])

    if (receiver.swift_receiver or receiver.swift_receiver_build_enabled_by) and receiver.has_attribute(STREAM_ATTRIBUTE):
        headers.add('"StreamMessageReceiver.h"')
    if receiver.has_swift_receiver_owner():
        headers.add('"SwiftReceiverOwner.h"')
    if receiver.is_swift_receiver() and receiver.has_attribute(WORK_QUEUE_ATTRIBUTE):
        headers.add('"WorkQueueMessageReceiver.h"')
        headers.add('<wtf/WorkQueue.h>')

    # For OptionalSharedPreferencesForWebProcess, which a Swift receiver's sharedPreferencesForWebProcess() returns.
    if receiver.is_swift_receiver() and receiver_needs_shared_preferences(receiver):
        headers.add('"SharedPreferencesForWebProcess.h"')
        if receiver.has_attribute(STREAM_ATTRIBUTE):
            headers.add('<wtf/Function.h>')

    # For IPC::CxxDecodedArgument, and the IPC::SwiftReplyEncoder of the encoders.
    if cxx_decoded_parameters(receiver) or cxx_encoded_reply_messages(receiver):
        headers.add('"SwiftCoding.h"')

    # For IPC::SwiftDecoder, which the dispatch functions that Swift implements take.
    if receiver.is_swift_implementation() and swift_implementation_messages(receiver):
        headers.add('"SwiftCoding.h"')

    # For IPC::SwiftLentStateDispatch, and the forwarder's reference to its state lender.
    if receiver.swift_receiver_state_lender:
        headers.add('"SwiftCoding.h"')
        headers.add('<wtf/RefPtr.h>')

    # The CxxSenders functions make the Refs and RefPtrs of their arguments' objects.
    if receiver.cxx_senders_enabled_by:
        for parameter in receiver.iterparameters():
            match = re.match(r'^(Ref|RefPtr)<(.+)>$', parameter.type)
            if match:
                headers.update(headers_for_type(match.group(2), for_implementation_file=True))

    if receiver.cxx_stream_senders_destination:
        headers.add('"StreamClientConnection.h"')
        headers.update(headers_for_type(receiver.cxx_stream_senders_destination, for_implementation_file=True))
        for message in filter(has_cxx_stream_sender, receiver.messages):
            for parameter in message.parameters + (message.reply_parameters or []):
                headers.update(headers_for_type(unwrap_if_untrusted(parameter.type), for_implementation_file=True))

    non_template_wtf_types = frozenset([
        'MachSendRight',
        'MediaType',
        'String',
    ])

    no_forward_declaration_types = types_that_cannot_be_forward_declared()
    for parameter in receiver.iterparameters():
        kind = parameter.kind
        type = parameter.type

        # The message class deals in the wrapped type, so forward declare that; the
        # wrapper's own header is still needed for the Arguments tuple.
        unwrapped_type = unwrap_untrusted(type)
        if unwrapped_type:
            headers.update(headers_for_type(type))
            type = unwrapped_type

        if type.startswith('std::optional<') and type.endswith('>'):
            type = type[14: len(type) - 1]

        if type.find('<') != -1 or type in no_forward_declaration_types:
            # Don't forward declare class templates.
            headers.update(headers_for_type(type))
            continue

        split = type.split('::')

        # Handle WTF types even if the WTF:: prefix is not given
        if split[0] in non_template_wtf_types:
            split.insert(0, 'WTF')

        if len(split) == 2:
            namespace = split[0]
            inner_type = split[1]
            types_by_namespace[namespace].add((kind, inner_type))
        elif len(split) > 2:
            # We probably have a nested struct, which means we can't forward declare it.
            # Include its header instead.
            headers.update(headers_for_type(type))

    forward_declarations = '\n'.join([forward_declarations_for_namespace(namespace, types) for (namespace, types) in sorted(types_by_namespace.items())])

    header_includes = []
    for header in sorted(headers):
        conditions = conditions_for_header(header)
        if conditions and not None in conditions:
            header_include = '#if %s\n' % ' || '.join(sorted(set(conditions)))
            header_include += '#include %s\n' % header
            header_include += '#endif\n'
            header_includes.append(header_include)
        else:
            header_includes.append('#include %s\n' % header)

    result = header_includes
    result.append('\n')
    result += forward_declarations

    def append_extra_swift_forward_declarations(result):
        swift_extra_types_by_namespace = collections.defaultdict(set)
        class_name = receiver.name
        weak_ref_class = class_name + 'WeakRef'
        forwarder_class = receiver.name + 'MessageForwarder'
        handler_namespace_name = 'WebKit'  # hard coded for now
        swift_extra_types_by_namespace[handler_namespace_name].add(('class', weak_ref_class))
        swift_extra_types_by_namespace[handler_namespace_name].add(('class', class_name))
        if not swift_receiver_runs_on_work_queue(receiver):
            # A main-thread forwarder's getMessageTarget() returns the Swift class it dispatches to.
            swift_extra_types_by_namespace[handler_namespace_name].add(('class', swift_receiver_target_class(receiver)))
        swift_extra_types_by_namespace[handler_namespace_name].add(('class', forwarder_class))
        if receiver.is_recordable():
            swift_extra_types_by_namespace[handler_namespace_name].add(('class', recorder_weak_ref_class(receiver)))
            swift_extra_types_by_namespace[handler_namespace_name].add(('class', recorder_forwarder_class(receiver)))
            if any(receiver.takes_swift_types(message) for message in recorded_messages(receiver)):
                swift_extra_types_by_namespace['IPC'].add(('class', 'SwiftReplyEncoder'))
        result += '\n'.join([forward_declarations_for_namespace(namespace, types) for (namespace, types) in sorted(swift_extra_types_by_namespace.items())])

    if_swift_enabled(receiver, result, append_extra_swift_forward_declarations, None)
    result.append('\n')

    return result


def message_to_completion_handler_using_declaration(receiver, message):
    completion_handler_name = message.name + 'CompletionHandler'
    return 'using %s = WTF::RefCountable<Messages::%s::%s::Reply>;' % (completion_handler_name, receiver.name, message.name)


# Messages whose Swift handlers reply through a C++ completion handler. A message that takes Swift
# types encodes its reply itself.
def messages_with_completion_handlers(receiver):
    return [x for x in receiver.messages if x.reply_parameters is not None and not receiver.takes_swift_types(x)]


def messages_with_distinct_reply_types(receiver):
    seen = set()
    result = []
    for message in messages_with_completion_handlers(receiver):
        key = tuple(parameter.type for parameter in message.reply_parameters)
        if key in seen:
            continue
        seen.add(key)
        result.append(message)
    return result


# A declaration or definition that the messages of the receiver with the message's reply types share, rendered for one of
# them, which names its completion handler: for one that has no condition if there is one, and otherwise for the first
# message under each condition, each under its condition.
def render_for_reply_types(receiver, message, render):
    key = tuple(parameter.type for parameter in message.reply_parameters)
    group = [other for other in messages_with_completion_handlers(receiver) if tuple(parameter.type for parameter in other.reply_parameters) == key]
    unconditional = [other for other in group if not other.condition]
    if unconditional:
        return render(unconditional[0])
    representatives = []
    for other in group:
        if other.condition not in [representative.condition for representative in representatives]:
            representatives.append(other)
    lines = []
    for index, representative in enumerate(representatives):
        lines.append('%s %s' % ('#if' if not index else '#elif', representative.condition))
        lines.append(render(representative))
    lines.append('#endif')
    return '\n'.join(lines)


def message_to_complete_with_default_reply_declaration(receiver, message):
    return 'void completeWithDefaultReply(%sCompletionHandler&);' % message.name


def message_to_complete_with_default_reply_definition(receiver, message):
    return '\n'.join([
        'void completeWithDefaultReply(%sCompletionHandler& completionHandler)' % message.name,
        '{',
        '    IPC::Connection::cancelReply<Messages::%s::%s>(*completionHandler);' % (receiver.name, message.name),
        '}',
    ])


# Drops a completion handler without calling it, as C++ that assigns over a completion handler it has not called: the
# sender gets no reply, and the completion handler's destructor does not assert, since it no longer holds a function.
def message_to_drop_without_reply_declaration(receiver, message):
    return 'void dropWithoutReply(%sCompletionHandler&);' % message.name


def message_to_drop_without_reply_definition(receiver, message):
    return '\n'.join([
        'void dropWithoutReply(%sCompletionHandler& completionHandler)' % message.name,
        '{',
        '    *completionHandler = { };',
        '}',
    ])


# The C++ type of a message's reply if it is a single primitive, which Swift passes through complete().
def swift_primitive_reply_type(message):
    reply_parameters = message.reply_parameters or []
    if len(reply_parameters) != 1:
        return None
    cpp_type = _strip_cpp_type_decorations(reply_parameters[0].type)
    return cpp_type if _swift_primitive_type_name(cpp_type) else None


# Messages whose Swift handlers reply through complete(): a single primitive, or several values, which Swift passes as the
# elements of the tuple it returns, and complete() moves into the C++ completion handler.
def messages_with_distinct_primitive_reply_types(receiver):
    return [x for x in messages_with_distinct_reply_types(receiver) if swift_primitive_reply_type(x) or len(x.reply_parameters) > 1]


# Whether complete() takes a reply value by value rather than by rvalue reference, which Swift passes with 'consuming:'.
def _complete_takes_by_value(parameter):
    return bool(_swift_primitive_type_name(_strip_cpp_type_decorations(parameter.type))) or parameter.kind.startswith('enum:')


# The declaration leaves the parameters unnamed, as Swift imports them.
def _complete_reply_parameters(message, named=True):
    if swift_primitive_reply_type(message):
        return '%s reply' % swift_primitive_reply_type(message)
    parameters = []
    for parameter in message.reply_parameters:
        cpp_type = _strip_cpp_type_decorations(parameter.type)
        declaration = cpp_type if _complete_takes_by_value(parameter) else '%s&&' % cpp_type
        parameters.append('%s %s' % (declaration, parameter.name) if named else declaration)
    return ', '.join(parameters)


def _complete_reply_arguments(message):
    if swift_primitive_reply_type(message):
        return 'reply'
    return ', '.join(parameter.name if _complete_takes_by_value(parameter) else 'WTF::move(%s)' % parameter.name for parameter in message.reply_parameters)


def message_to_complete_declaration(receiver, message):
    if swift_primitive_reply_type(message):
        return 'void complete(%sCompletionHandler&, %s);' % (message.name, swift_primitive_reply_type(message))
    return 'void complete(%sCompletionHandler&, %s);' % (message.name, _complete_reply_parameters(message, named=False))


def message_to_complete_definition(receiver, message):
    return '\n'.join([
        'void complete(%sCompletionHandler& completionHandler, %s)' % (message.name, _complete_reply_parameters(message)),
        '{',
        '    (*completionHandler)(%s);' % _complete_reply_arguments(message),
        '}',
    ])


# A 'Recordable' receiver's recorder, the hand-written Swift class whose record(_:) takes each message as a value, and the
# generated classes that dispatch the messages to it.
def recorder_class(receiver):
    return receiver.name + 'Recorder'


def recorder_weak_ref_class(receiver):
    return receiver.name + 'RecorderWeakRef'


def recorder_forwarder_class(receiver):
    return receiver.name + 'RecorderMessageForwarder'


def recorded_message_encoder_class(receiver):
    return receiver.name + 'RecordedMessageEncoder'


# The messages of a 'Recordable' receiver that a recording keeps.
def recorded_messages(receiver):
    return [message for message in receiver.messages if not message.is_async_reply and not message.has_attribute(NOT_RECORDED_ATTRIBUTE)]


def recorded_message_encoder_parameters(message):
    return ', '.join('%s %s' % (function_parameter_type(parameter.type, parameter.kind), parameter.name) for parameter in message.parameters)


def recorder_forwarder_class_declaration(receiver, handler_namespace):
    forwarder_class = recorder_forwarder_class(receiver)
    weak_ref_class = recorder_weak_ref_class(receiver)
    result = []
    result.append('// The forwarder of a recorder of the messages: it decodes each message as the receiver\'s forwarder does, and passes its\n')
    result.append('// arguments to the recorder rather than to a handler. It keeps the recorder.\n')
    result.append('class ' + forwarder_class + ' final : public IPC::StreamMessageReceiver {\n')
    result.append('public:\n')
    result.append('    static Ref<' + forwarder_class + '> createFromWeak(' + handler_namespace + '::' + weak_ref_class + '* WTF_NONNULL handler)\n')
    result.append('    {\n')
    result.append('        return adoptRef(*new ' + forwarder_class + '(handler));\n')
    result.append('    }\n')
    result.append('    ~' + forwarder_class + '();\n')
    result.append('    void didReceiveStreamMessage(IPC::StreamServerConnection&, IPC::Decoder&) final;\n')
    result.append('    // Gives the recorder the messages that another process encoded as it recorded them: false if one is invalid.\n')
    result.append('    bool didReceiveRecordedMessages(std::span<const uint8_t>);\n')
    result.append('    void ref() const { StreamMessageReceiver::ref(); }\n')
    result.append('    void deref() const { StreamMessageReceiver::deref(); }\n')
    result.append('private:\n')
    result.append('    ' + forwarder_class + '(' + handler_namespace + '::' + weak_ref_class + '* WTF_NONNULL);\n')
    result.append('    void dispatch(IPC::StreamServerConnection*, IPC::Decoder&);\n')
    result.append('    std::unique_ptr<' + handler_namespace + '::' + weak_ref_class + '> m_handler;\n')
    result.append('} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);\n\n')
    encoder_class = recorded_message_encoder_class(receiver)
    result.append('// Encodes the messages of a recording one after another, as the stream sends them, for a recorder in another process to\n')
    result.append('// record again (%s::didReceiveRecordedMessages()).\n' % forwarder_class)
    result.append('class %s {\n' % encoder_class)
    result.append('public:\n')
    for condition, messages in itertools.groupby(recorded_messages(receiver), lambda m: m.condition):
        if condition:
            result.append('#if %s\n' % condition)
        for message in messages:
            if receiver.takes_swift_types(message):
                # Swift encodes the arguments of a message that takes Swift types into the encoder of the message.
                result.append('    IPC::SwiftReplyEncoder* WTF_NONNULL encoderFor%s() SWIFT_RETURNS_RETAINED;\n' % message.name)
            else:
                result.append('    void encode%s(%s);\n' % (message.name, recorded_message_encoder_parameters(message)))
        if condition:
            result.append('#endif\n')
    if any(receiver.takes_swift_types(message) for message in recorded_messages(receiver)):
        result.append('    void appendEncodedMessage(IPC::SwiftReplyEncoder&);\n')
    result.append('    Vector<uint8_t> takeEncodedMessages() { return std::exchange(m_encodedMessages, { }); }\n')
    result.append('private:\n')
    result.append('    Vector<uint8_t> m_encodedMessages;\n')
    result.append('};\n\n')
    return result


# The recorder forwarder's methods: its dispatch of each message to the recorder's generated dispatch, which records it.
def recorder_forwarder_methods(receiver):
    forwarder_class = recorder_forwarder_class(receiver)
    weak_ref_class = recorder_weak_ref_class(receiver)
    result = []
    result.append('void %s::didReceiveStreamMessage(IPC::StreamServerConnection& connection, IPC::Decoder& decoder)\n' % forwarder_class)
    result.append('{\n')
    result.append('    dispatch(&connection, decoder);\n')
    result.append('}\n')
    result.append('\n')
    result.append('bool %s::didReceiveRecordedMessages(std::span<const uint8_t> messages)\n' % forwarder_class)
    result.append('{\n')
    result.append('    return IPC::forEachRecordedMessage(messages, [&](IPC::Decoder& decoder) {\n')
    result.append('        dispatch(nullptr, decoder);\n')
    result.append('        return decoder.isValid();\n')
    result.append('    });\n')
    result.append('}\n')
    result.append('\n')
    result.append('void %s::dispatch(IPC::StreamServerConnection* connection, IPC::Decoder& decoder)\n' % forwarder_class)
    result.append('{\n')
    for condition, messages in itertools.groupby(receiver.messages, lambda m: m.condition):
        if condition:
            result.append('#if %s\n' % condition)
        for message in messages:
            if message.is_async_reply:
                continue
            result.append('    if (decoder.messageName() == Messages::%s::%s::name()) {\n' % (receiver.name, message.name))
            function = 'handleSwiftTypesRecordedMessage' if receiver.takes_swift_types(message) else 'handleSwiftRecordedMessage'
            result.append('        IPC::%s<Messages::%s::%s>(connection, decoder, m_handler.get(), &%s::dispatch%s);\n' % (function, receiver.name, message.name, weak_ref_class, message.name))
            result.append('        return;\n')
            result.append('    }\n')
        if condition:
            result.append('#endif\n')
    result.append('    RELEASE_LOG_ERROR(IPC, "Unhandled stream message %s to %" PRIu64, IPC::description(decoder.messageName()).characters(), decoder.destinationID());\n')
    result.append('    decoder.markInvalid();\n')
    result.append('}\n')
    result.append('\n')
    # Workaround for rdar://163107752
    result.append('static std::unique_ptr<%s> make%sUniquePtr(%s* WTF_NONNULL handler)\n' % (weak_ref_class, weak_ref_class, weak_ref_class))
    result.append('{\n')
    result.append('    auto newRef = _impl::_impl_%s::makeRetained(handler);\n' % weak_ref_class)
    result.append('    return WTF::makeUniqueWithoutFastMallocCheck<%s>(newRef);\n' % weak_ref_class)
    result.append('}\n')
    result.append('\n')
    result.append('%s::%s(%s* WTF_NONNULL target)\n' % (forwarder_class, forwarder_class, weak_ref_class))
    result.append('    : m_handler(make%sUniquePtr(target))\n' % weak_ref_class)
    result.append('{\n')
    result.append('}\n')
    result.append('\n')
    result.append('%s::~%s()\n' % (forwarder_class, forwarder_class))
    result.append('{\n')
    result.append('}\n')
    result.append('\n')
    encoder_class = recorded_message_encoder_class(receiver)
    for condition, messages in itertools.groupby(recorded_messages(receiver), lambda m: m.condition):
        if condition:
            result.append('#if %s\n' % condition)
        for message in messages:
            if receiver.takes_swift_types(message):
                result.append('IPC::SwiftReplyEncoder* %s::encoderFor%s()\n' % (encoder_class, message.name))
                result.append('{\n')
                result.append('    return IPC::SwiftReplyEncoder::createForRecordedMessage(Messages::%s::%s::name());\n' % (receiver.name, message.name))
                result.append('}\n')
                result.append('\n')
                continue
            result.append('void %s::encode%s(%s)\n' % (encoder_class, message.name, recorded_message_encoder_parameters(message)))
            result.append('{\n')
            result.append('    IPC::appendRecordedMessage(m_encodedMessages, Messages::%s::%s::name()%s);\n' % (receiver.name, message.name, ''.join(', %s' % parameter.name for parameter in message.parameters)))
            result.append('}\n')
            result.append('\n')
        if condition:
            result.append('#endif\n')
            result.append('\n')
    if any(receiver.takes_swift_types(message) for message in recorded_messages(receiver)):
        result.append('void %s::appendEncodedMessage(IPC::SwiftReplyEncoder& encoder)\n' % encoder_class)
        result.append('{\n')
        result.append('    IPC::appendSwiftEncodedRecordedMessage(m_encodedMessages, encoder);\n')
        result.append('}\n')
        result.append('\n')
    return result


# The Swift form of a message's condition, for the recorded form and the recorder's dispatch of a 'Recordable' receiver.
def recordable_swift_condition(receiver, message):
    try:
        return swift_types.swift_condition(message.condition)
    except swift_types.UnmappableSwiftCondition as error:
        raise Exception('ERROR: Message %s.%s is under a condition Swift cannot evaluate: %s' % (receiver.name, message.name, error))


def recorded_swift_type_name(receiver, message, parameter):
    if receiver.takes_swift_types(message):
        return swift_types.swift_type_and_coder(parameter.type)[0]
    return swift_type_name(parameter.recorded_as_type() or parameter.type)


# For a 'Recordable' receiver: the messages as values, which a recording keeps, and their replay through the receiver's
# handlers; the recorder's dispatch of each message, which C++ calls with the arguments it decoded and which gives the
# recorder the message as a value; and the creation of the recorder's forwarder. A 'NotRecorded' message has no value: the
# recorder's dispatch calls the recorder's own handler of it.
def generate_swift_recorded_messages(receiver):
    class_name = receiver.name
    weak_ref_class = recorder_weak_ref_class(receiver)
    all_messages = [message for message in receiver.messages if not message.is_async_reply]
    messages = recorded_messages(receiver)

    def surround_in_swift_condition(lines, message, indent):
        if not message.condition:
            return lines
        return ['%s#if %s\n' % (indent, recordable_swift_condition(receiver, message))] + lines + ['%s#endif\n' % indent]

    result = []
    result.append('\n')
    result.append('// The messages as values, which a recorder of them keeps: an argument with \'RecordedAs=\' as the type that names.\n')
    result.append('extension %s {\n' % class_name)
    result.append('    enum RecordedMessage {\n')
    for message in messages:
        if message.parameters:
            payload = ', '.join('%s: %s' % (parameter.name, recorded_swift_type_name(receiver, message, parameter)) for parameter in message.parameters)
            lines = ['        case %s(%s)\n' % (handler_function_name(message), payload)]
        else:
            lines = ['        case %s\n' % handler_function_name(message)]
        result += surround_in_swift_condition(lines, message, '        ')
    result.append('    }\n')
    result.append('\n')
    result.append('    // Calls the handler of each message in turn, as the forwarder does for a message it receives, with the state lent for\n')
    result.append('    // the whole replay. A handler that finds a message invalid only skips it: the recorder checked each message when it\n')
    result.append('    // recorded it.\n')
    result.append('    static func replay(_ messages: borrowing [RecordedMessage], to target: %s, state: inout State) {\n' % class_name)
    result.append('        for index in messages.indices {\n')
    result.append('            switch messages[index] {\n')
    for message in messages:
        if message.parameters:
            bindings = ', '.join('let %s' % parameter.name for parameter in message.parameters)
            lines = ['            case .%s(%s):\n' % (handler_function_name(message), bindings)]
        else:
            lines = ['            case .%s:\n' % handler_function_name(message)]
        arguments = ['state: &state'] + ['%s: %s' % (parameter.name, '%s.argument()' % parameter.name if parameter.recorded_as_type() else parameter.name) for parameter in message.parameters]
        lines.append('                _ = try? mayThrowInvalidMessage(\n')
        lines.append('                    target.%s(\n' % handler_function_name(message))
        lines.append(',\n'.join(['                        %s' % argument for argument in arguments]))
        lines.append('\n                    )\n')
        lines.append('                )\n')
        result += surround_in_swift_condition(lines, message, '            ')
    result.append('            }\n')
    result.append('        }\n')
    result.append('    }\n')
    result.append('\n')
    result.append('    // Encodes each message in turn as the stream sends it, for a recorder in another process to record again.\n')
    result.append('    static func encode(_ messages: borrowing [RecordedMessage], to encoder: inout WebKit.%s) {\n' % recorded_message_encoder_class(receiver))
    result.append('        for index in messages.indices {\n')
    result.append('            switch messages[index] {\n')
    for message in messages:
        if message.parameters:
            bindings = ', '.join('let %s' % parameter.name for parameter in message.parameters)
            lines = ['            case .%s(%s):\n' % (handler_function_name(message), bindings)]
        else:
            lines = ['            case .%s:\n' % handler_function_name(message)]
        if receiver.takes_swift_types(message):
            lines.append('                let messageEncoder = encoder.encoderFor%s()\n' % message.name)
            for parameter in message.parameters:
                lines.append('                %s.encode(%s, to: messageEncoder)\n' % (swift_types.swift_coder(parameter.type), parameter.name))
            lines.append('                encoder.appendEncodedMessage(messageEncoder)\n')
            result += surround_in_swift_condition(lines, message, '            ')
            continue
        arguments = ['%s.argument()' % parameter.name if parameter.recorded_as_type() else parameter.name for parameter in message.parameters]
        lines.append('                encoder.encode%s(%s)\n' % (message.name, ', '.join(arguments)))
        result += surround_in_swift_condition(lines, message, '            ')
    result.append('            }\n')
    result.append('        }\n')
    result.append('    }\n')
    result.append('}\n')
    result.append('\n')
    result.append('// The dispatch of each message to a recorder, which C++ calls on the stream connection\'s work queue with the arguments it\n')
    result.append('// decoded. The forwarder keeps the recorder, which must not keep the forwarder.\n')
    result.append('@_expose(Cxx)\n')
    result.append('final class %s {\n' % weak_ref_class)
    result.append('    private let target: %s\n' % recorder_class(receiver))
    result.append('    init(target: %s) {\n' % recorder_class(receiver))
    result.append('        self.target = target\n')
    result.append('    }\n')
    for message in all_messages:
        takes_swift_types = receiver.takes_swift_types(message)
        if takes_swift_types:
            parameters = ['decoder: inout IPC.SwiftDecoder']
        else:
            parameters = ['%s: %s%s' % (parameter.name, swift_borrowing_prefix(parameter.type), swift_type_name(parameter.type)) for parameter in message.parameters]
        lines = ['\n']
        lines.append('    @used\n')
        if parameters:
            lines.append('    func dispatch%s(\n' % message.name)
            lines.append(',\n'.join(['        %s' % parameter for parameter in parameters]))
            lines.append('\n    ) -> IPC.SwiftLentStateDispatch {\n')
        else:
            lines.append('    func dispatch%s() -> IPC.SwiftLentStateDispatch {\n' % message.name)
        if takes_swift_types:
            lines += swift_types_argument_decoding(message, '        ')
        lines.append('        do throws(InvalidMessage) {\n')
        if message.has_attribute(NOT_RECORDED_ATTRIBUTE):
            arguments = ['%s: %s' % (parameter.name, parameter.name) for parameter in message.parameters]
            lines.append('            try mayThrowInvalidMessage(\n')
            lines.append('                target.%s(%s)\n' % (handler_function_name(message), ', '.join(arguments)))
            lines.append('            )\n')
        elif message.parameters:
            values = ['%s: %s' % (parameter.name, '%s(%s)' % (recorded_swift_type_name(receiver, message, parameter), parameter.name) if parameter.recorded_as_type() else parameter.name) for parameter in message.parameters]
            lines.append('            try target.record(\n')
            lines.append('                .%s(\n' % handler_function_name(message))
            lines.append(',\n'.join(['                    %s' % value for value in values]))
            lines.append('\n                )\n')
            lines.append('            )\n')
        else:
            lines.append('            try target.record(.%s)\n' % handler_function_name(message))
        lines.append('        } catch {\n')
        lines.append('            return .Invalid\n')
        lines.append('        }\n')
        lines.append('        return .Handled\n')
        lines.append('    }\n')
        if message.condition:
            lines.insert(0, '\n    #if %s' % recordable_swift_condition(receiver, message))
            lines.append('    #endif\n')
        result += lines
    result.append('}\n')
    append_message_forwarder_creation(result, recorder_forwarder_class(receiver), 'Ref' + recorder_forwarder_class(receiver), recorder_class(receiver), weak_ref_class)
    return result


def generate_messages_header(receiver):
    result = []

    result.append(_license_header)
    result.append('\n')
    result.append('#pragma once\n')
    result.append('\n')

    if receiver.condition:
        result.append('#include <wtf/Platform.h>\n')
        result.append('#if %s\n\n' % receiver.condition)

    result += forward_declarations_and_headers(receiver)

    def append_message_forwarder_class_for_swift(result):
        class_name = receiver.name
        weak_ref_class = class_name + 'WeakRef'
        handler_namespace = 'WebKit'  # hard-coded for now
        forwarder_class = receiver.name + 'MessageForwarder'
        ref_forwarder_class = 'Ref' + forwarder_class

        sync_messages = []
        for message in receiver.messages:
            if message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
                sync_messages.append(message)

        lender = receiver.swift_receiver_state_lender
        if lender:
            lender_namespace, lender_name = swift_state_lender_namespace_and_name(receiver)
            result.append('namespace %s {\nclass %s;\n}\n\n' % (lender_namespace, lender_name))
        result.append('namespace ' + handler_namespace + ' {\n\n')
        is_stream = receiver.has_attribute(STREAM_ATTRIBUTE)
        is_work_queue = receiver.has_attribute(WORK_QUEUE_ATTRIBUTE)
        work_queue_receiver = 'IPC::WorkQueueMessageReceiver<WTF::DestructionThread::Any>'
        if is_stream and receiver.has_swift_receiver_owner():
            result.append('// The owner\'s client: it keeps this from its start until its work queue stops.\n')
            result.append('class ' + forwarder_class + ' final : public IPC::StreamMessageReceiver, public IPC::SwiftReceiverOwnerClient {\n')
        elif is_stream:
            result.append('class ' + forwarder_class + ' final : public IPC::StreamMessageReceiver {\n')
        elif is_work_queue:
            result.append('// Registered with startReceivingMessages() on one serial queue, which the handlers are confined to.\n')
            result.append('// It keeps its target alive, so the target must not keep it.\n')
            result.append('class ' + forwarder_class + ' final : public ' + work_queue_receiver + ' {\n')
        else:
            result.append('class ' + forwarder_class + ': public RefCounted<' + forwarder_class + '>, public IPC::MessageReceiver {\n')
        result.append('public:\n')
        result.append('    static Ref<' + forwarder_class + '> createFromWeak(' + handler_namespace + '::' + weak_ref_class + '* WTF_NONNULL handler)\n')
        result.append('    {\n')
        result.append('        return adoptRef(*new ' + forwarder_class + '(handler));\n')
        result.append('    }\n')
        result.append('    ~' + forwarder_class + '();\n')
        if is_stream:
            result.append('    void didReceiveStreamMessage(IPC::StreamServerConnection&, IPC::Decoder&) final;\n')
        elif is_work_queue:
            result.append('    void didReceiveMessage(IPC::Connection&, IPC::Decoder&) final;\n')
        else:
            result.append('    void didReceiveMessage(IPC::Connection&, IPC::Decoder&);\n')
        if receiver.has_swift_receiver_owner():
            for hook in SWIFT_RECEIVER_OWNER_CLIENT_FUNCTIONS:
                result.append('    void %s() final;\n' % hook)
        if not is_stream and (sync_messages or receiver.has_attribute(WANTS_DISPATCH_MESSAGE_ATTRIBUTE)):
            result.append('    void didReceiveSyncMessage(IPC::Connection&, IPC::Decoder&, UniqueRef<IPC::Encoder>&)%s;\n' % (' final' if is_work_queue else ''))
        if is_stream:
            result.append('    void ref() const { StreamMessageReceiver::ref(); }\n')
            result.append('    void deref() const { StreamMessageReceiver::deref(); }\n')
            if receiver_needs_shared_preferences(receiver):
                result.append('    // Lets the C++ that registers the receiver supply its shared preferences, which dispatch otherwise asks Swift for.\n')
                result.append('    void setSharedPreferencesProvider(Function<std::optional<SharedPreferencesForWebProcess>()>&& provider) { m_sharedPreferencesProvider = WTF::move(provider); }\n')
            if lender:
                result.append('    // Lets the C++ that registers the receiver lend its handlers the state they take inout, through the lender\'s\n')
                result.append('    // lendSwiftReceiverState(), for one message at a time. The forwarder keeps the lender, so the lender must not keep it.\n')
                result.append('    void setStateLender(%s&);\n' % lender)
        elif is_work_queue:
            result.append('    void ref() const final { ' + work_queue_receiver + '::ref(); }\n')
            result.append('    void deref() const final { ' + work_queue_receiver + '::deref(); }\n')
            result.append('    // Registers this for the messages to destinationID on connection, dispatched on workQueue, which it records as\n')
            result.append('    // the queue its handlers are confined to. Registering again, for another destination, must name the same queue.\n')
            result.append('    void startReceivingMessages(IPC::Connection&, WorkQueue&, uint64_t destinationID = 0);\n')
            if receiver_needs_shared_preferences(receiver):
                result.append('    // Sets the shared preferences that dispatch checks messages against, which it keeps: before the first\n')
                result.append('    // startReceivingMessages(), on the thread that calls it, and after it, on the work queue, after the messages\n')
                result.append('    // already dispatched to it. Until they are set, every message is disabled.\n')
                result.append('    void updateSharedPreferences(SharedPreferencesForWebProcess);\n')
        else:
            result.append('    void ref() const final { RefCounted::ref(); }\n')
            result.append('    void deref() const final { RefCounted::deref(); }\n')
        result.append('private:\n')
        result.append('    ' + forwarder_class + '(' + handler_namespace + '::' + weak_ref_class + '* WTF_NONNULL);\n')
        if not swift_receiver_runs_on_work_queue(receiver):
            result.append('    std::optional<' + handler_namespace + '::' + swift_receiver_target_class(receiver) + '> getMessageTarget();\n')
        result.append('    std::unique_ptr<' + handler_namespace + '::' + weak_ref_class + '> m_handler;\n')
        if is_stream and receiver_needs_shared_preferences(receiver):
            result.append('    Function<std::optional<SharedPreferencesForWebProcess>()> m_sharedPreferencesProvider;\n')
        if is_work_queue and receiver_needs_shared_preferences(receiver):
            result.append('    std::optional<SharedPreferencesForWebProcess> m_sharedPreferences;\n')
        if lender:
            result.append('    RefPtr<%s> m_stateLender;\n' % lender)
        if is_work_queue:
            result.append('    RefPtr<WorkQueue> m_workQueue;\n')
        result.append('} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);\n\n')
        if receiver.is_recordable():
            result += recorder_forwarder_class_declaration(receiver, handler_namespace)
        if receiver_needs_shared_preferences(receiver):
            result.append('using OptionalSharedPreferencesForWebProcess = std::optional<SharedPreferencesForWebProcess>;\n\n')
        result.append('}\n')
        result.append('\n')
        result.append('using %s = Ref<WebKit::%s>;\n' % (ref_forwarder_class, forwarder_class))
        if receiver.is_recordable():
            result.append('using Ref%s = Ref<WebKit::%s>;\n' % (recorder_forwarder_class(receiver), recorder_forwarder_class(receiver)))
        result.append('\n')
    if_swift_enabled(receiver, result, append_message_forwarder_class_for_swift, None)

    def append_swift_type_aliases(result):
        aliases = swift_type_aliases(receiver)
        for namespace in sorted(aliases):
            result.append('namespace %s {\n' % namespace)
            for alias in sorted(aliases[namespace]):
                result.append(surround_in_condition('using %s = %s;\n' % (alias, aliases[namespace][alias]), swift_type_alias_condition(receiver, namespace, alias)))
            result.append('}\n')
            result.append('\n')
    if swift_type_aliases(receiver):
        if_swift_enabled(receiver, result, append_swift_type_aliases, None)

    result.append('namespace Messages {\nnamespace %s {\n' % receiver.name)
    result.append('\n')
    result.append('static inline IPC::ReceiverName messageReceiverName()\n')
    result.append('{\n')
    if (receiver.receiver_dispatched_to):
        result.append('#if ASSERT_ENABLED\n')
        result.append('    static std::once_flag onceFlag;\n')
        result.append('    std::call_once(\n')
        result.append('        onceFlag,\n')
        result.append('        [&] {\n')
        result += generate_dispatched_for_x(receiver.receiver_dispatched_to, spacing='            ')
        result.append('        }\n')
        result.append('    );\n')
        result.append('#endif\n')
    result.append('    return IPC::ReceiverName::%s;\n' % receiver.name)
    result.append('}\n')
    result.append('\n')
    result.append('\n'.join([message_to_struct_declaration(receiver, x) for x in receiver.messages]))
    result.append('\n')
    if receiver.has_attribute(CXX_SENDERS_ATTRIBUTE):
        result += generate_cxx_senders(receiver)
    if receiver.cxx_stream_senders_destination:
        result += generate_cxx_stream_senders(receiver)
    result.append('} // namespace %s\n} // namespace Messages\n' % receiver.name)

    def append_completion_handler_types_for_swift(result):
        reply_messages = messages_with_completion_handlers(receiver)
        result.append('\n')
        result.append('namespace CompletionHandlers {\nnamespace %s {\n' % receiver.name)
        result.append('\n'.join([surround_in_condition(message_to_completion_handler_using_declaration(receiver, x) + '\n', x.condition).rstrip('\n') for x in reply_messages]))
        result.append('\n')
        if reply_messages:
            result.append('\n')
            result.append('\n\n'.join([render_for_reply_types(receiver, x, lambda m: message_to_complete_with_default_reply_declaration(receiver, m) + '\n' + message_to_drop_without_reply_declaration(receiver, m)) for x in messages_with_distinct_reply_types(receiver)]))
            result.append('\n')
            for message in messages_with_distinct_primitive_reply_types(receiver):
                result.append('\n%s\n' % render_for_reply_types(receiver, message, lambda m: message_to_complete_declaration(receiver, m)))
        result.append('} // namespace %s\n} // namespace CompletionHandlers\n' % receiver.name)
        result.append('\n')
    if_swift_enabled(receiver, result, append_completion_handler_types_for_swift, None)

    def append_cxx_decoded_arguments_for_swift(result):
        result.append('namespace CxxDecodedArguments {\nnamespace %s {\n' % receiver.name)
        result.append('\n')
        for message, parameter in cxx_decoded_parameters(receiver):
            declaration = 'using %s = IPC::CxxDecodedArgument<%s>;\n' % (cxx_decoded_argument_name(message, parameter), parameter.type)
            result.append(surround_in_condition(declaration, message.condition))
        result.append('\n')
        result.append('} // namespace %s\n} // namespace CxxDecodedArguments\n' % receiver.name)
        result.append('\n')
    if cxx_decoded_parameters(receiver):
        if receiver.is_swift_implementation():
            append_cxx_decoded_arguments_for_swift(result)
        else:
            if_swift_enabled(receiver, result, append_cxx_decoded_arguments_for_swift, None)

    # What Swift calls to take a C++-decoded argument and to encode a C++-encoded reply, which it can't: a function template
    # or a type without a Swift form. The receiver's .cpp defines them, where the types are complete.
    # They are built under the condition the receiver's Swift implementation is built with, as the code that calls them is.
    if cxx_decoded_taker_types(receiver) or cxx_encoded_reply_messages(receiver):
        taker_condition = receiver.swift_implementation_build_enabled_by
        if taker_condition:
            result.append('#if ENABLE(%s)\n' % taker_condition)
        if cxx_decoded_taker_types(receiver):
            result.append('namespace IPC {\n\n')
            for type, conditions in cxx_decoded_taker_types(receiver):
                result.append(surround_in_conditions('%s takeDecoded(CxxDecodedArgument<%s>&);\n' % (type, type), conditions))
            result.append('\n} // namespace IPC\n\n')
        if cxx_encoded_reply_messages(receiver):
            result.append('namespace CxxEncodedReplies {\nnamespace %s {\n\n' % receiver.name)
            for message in cxx_encoded_reply_messages(receiver):
                result.append(surround_in_condition('void %s;\n' % cxx_encoded_reply_function(message, False), message.condition))
            result.append('\n} // namespace %s\n} // namespace CxxEncodedReplies\n\n' % receiver.name)
        if taker_condition:
            result.append('#endif // ENABLE(%s)\n\n' % taker_condition)

    if receiver.is_swift_implementation() and (swift_implementation_messages(receiver) or not receiver.swift_state):
        # Each is declared whatever the message's condition, as it takes no type the condition could remove.
        result.append('namespace %s {\nclass %s;\n}\n\n' % (receiver.namespace, receiver.name))
        result.append('// What %sMessageReceiver.swift implements, with @cxx @implementation: the dispatch of each message that\n' % receiver.name)
        result.append('// takes Swift types, which decodes it and calls the handler, and returns false if it is malformed.\n')
        result.append('namespace SwiftDispatch {\nnamespace %s {\n\n' % receiver.name)
        for message in swift_implementation_messages(receiver):
            result.append('bool dispatch%s(%s);\n' % (message.name, ', '.join(swift_implementation_dispatch_parameters(receiver, message))))
        result.append('\n} // namespace %s\n} // namespace SwiftDispatch\n\n' % receiver.name)

    if receiver.condition:
        result.append('\n#endif // %s\n' % receiver.condition)

    return ''.join(result)


_SWIFT_WRAPPER_TEMPLATES = ('Ref', 'RefPtr', 'Vector', 'std::optional', 'IPC::Untrusted')

# C++ types that Swift imports as noncopyable, which a Swift parameter has to say it borrows.
_SWIFT_NONCOPYABLE_TYPES = frozenset(['IPC::Semaphore', 'WebCore::SharedMemory::Handle'])


def swift_borrowing_prefix(cpp_type):
    return 'borrowing ' if _strip_cpp_type_decorations(cpp_type) in _SWIFT_NONCOPYABLE_TYPES else ''


# The prefix of the alias Swift names a wrapper template's instantiation with: NS::OptionalT for std::optional<NS::T>,
# NS::UntrustedT for IPC::Untrusted<NS::T>. An IPC::Untrusted<> parameter reaches only a message whose arguments C++
# decodes (model.py refuses it on one that takes Swift types), and its Swift handler opens it only through the
# validation functions C++ declares for Swift, as a C++ handler does through validate().
_SWIFT_WRAPPER_ALIAS_PREFIXES = {'std::optional': 'Optional', 'IPC::Untrusted': 'Untrusted'}


# The Swift class a Swift receiver's forwarder dispatches to: its 'SwiftTarget=', when a C++ class keeps the receiver's name.
def swift_receiver_target_class(receiver):
    return receiver.swift_target or receiver.name


# Plain C structs that a Swift bridge header declares outside any namespace.
_SWIFT_GLOBAL_TYPES = frozenset(['CGRendererColorValue'])


class UnmappableSwiftType(Exception):
    pass


# The Swift spelling of a builtin_types entry, derived rather than tabulated. Entries that are not
# primitives at all (WebCore::TrackID) fall through to the namespaced rule.
def _swift_primitive_type_name(cpp_type):
    if cpp_type not in builtin_types:
        return None
    if cpp_type == 'size_t':
        return 'Int'
    if cpp_type in ('bool', 'float', 'double'):
        return cpp_type.capitalize()
    match = re.match(r'^(u?)int(\d+)_t$', cpp_type)
    return '%sInt%s' % ('U' if match.group(1) else '', match.group(2)) if match else None


def _strip_cpp_type_decorations(cpp_type):
    return re.sub(r'^(?:const\s+|struct\s+|class\s+|enum\s+)+', '', cpp_type.strip()).rstrip('&').strip()


def swift_type_name(cpp_type):
    cpp_type = _strip_cpp_type_decorations(cpp_type)

    primitive = _swift_primitive_type_name(cpp_type)
    if primitive:
        return primitive

    # A bare unsigned is 32 bits on every platform WebKit supports, and Swift imports it as UInt32.
    if cpp_type == 'unsigned':
        return 'UInt32'

    match = re.match(r'^(%s)<(.+)>$' % '|'.join(_SWIFT_WRAPPER_TEMPLATES), cpp_type)
    if match:
        # Ref<WebKit::FrameState> -> WebKit.RefFrameState, matching the alias declared for Swift.
        inner_name = swift_type_name(match.group(2))
        if '.' not in inner_name:
            raise UnmappableSwiftType("Cannot derive the Swift name of '%s': '%s' has no namespace to "
                                      "hang the alias off." % (cpp_type, match.group(2)))
        namespace, inner = inner_name.rsplit('.', 1)
        return '%s.%s%s' % (namespace, _SWIFT_WRAPPER_ALIAS_PREFIXES.get(match.group(1), match.group(1)), inner)

    match = re.match(r'^([A-Za-z_][A-Za-z_0-9]*)::([A-Za-z_][A-Za-z_0-9]*)$', cpp_type)
    if match:
        return '%s.%s' % (match.group(1), match.group(2))

    # A type nested in a class, such as WebCore::SharedMemory::Handle.
    if re.match(r'^[A-Za-z_][A-Za-z_0-9]*(::[A-Za-z_][A-Za-z_0-9]*){2,}$', cpp_type):
        return cpp_type.replace('::', '.')

    # .messages.in namespaces everything except WTF, which it writes unqualified: String, URL,
    # Seconds and so on. A non-WTF unqualified typedef would produce a Swift compile error naming
    # the type, rather than anything silent.
    if cpp_type in _SWIFT_GLOBAL_TYPES:
        return cpp_type
    if re.match(r'^[A-Za-z_][A-Za-z_0-9]*$', cpp_type):
        return 'WTF.%s' % cpp_type

    raise UnmappableSwiftType(
        "Cannot derive the Swift name of '%s'. Either give it an alias following the existing "
        "convention (Ref<NS::T> as NS::RefT) or teach swift_type_name() about it." % cpp_type)


def _cpp_type_with_qualified_templates(cpp_type):
    cpp_type = _strip_cpp_type_decorations(cpp_type)
    match = re.match(r'^(%s)<(.+)>$' % '|'.join(_SWIFT_WRAPPER_TEMPLATES), cpp_type)
    if match:
        template = match.group(1) if '::' in match.group(1) else 'WTF::%s' % match.group(1)
        return '%s<%s>' % (template, _cpp_type_with_qualified_templates(match.group(2)))
    return cpp_type


# Swift cannot spell Ref<WebKit::FrameState>, so it names an alias instead. Emit the aliases the
# generated Swift needs rather than expecting them to be declared - and kept in step - by hand.
def swift_type_alias(cpp_type):
    cpp_type = _strip_cpp_type_decorations(cpp_type)
    if not re.match(r'^(%s)<' % '|'.join(_SWIFT_WRAPPER_TEMPLATES), cpp_type):
        return None
    try:
        namespace, alias = swift_type_name(cpp_type).split('.', 1)
    except UnmappableSwiftType:
        return None
    return (namespace, alias, _cpp_type_with_qualified_templates(cpp_type))


def swift_type_aliases(receiver):
    aliases = {}
    for message in receiver.messages:
        if message.is_async_reply or receiver.takes_swift_types(message):
            continue
        for parameter in list(message.parameters) + list(message.reply_parameters or []):
            alias = swift_type_alias(parameter.type)
            if alias:
                aliases.setdefault(alias[0], {})[alias[1]] = alias[2]
    return aliases


# The condition an alias is declared under: that of the messages that use it, none if one of them has none, so that an alias
# of a type that only a conditional message names (Vector<WebModel::PortalContentSource>) is not declared without it.
def swift_type_alias_condition(receiver, namespace, alias):
    conditions = []
    for message in receiver.messages:
        if message.is_async_reply or receiver.takes_swift_types(message):
            continue
        for parameter in list(message.parameters) + list(message.reply_parameters or []):
            found = swift_type_alias(parameter.type)
            if found and found[0] == namespace and found[1] == alias:
                if not message.condition:
                    return None
                if message.condition not in conditions:
                    conditions.append(message.condition)
    return ' || '.join(conditions) if len(conditions) < 2 else ' || '.join('(%s)' % condition for condition in conditions)


# The generated trampoline that catches a failed message check on behalf of a throwing Swift handler.
# It lives on <Receiver>WeakRef because Swift does not export extension members to C++ and a
# generator cannot add members to the hand-written receiver class.
# The namespace and name of the C++ class that lends a Swift stream receiver's handlers their state.
def swift_state_lender_namespace_and_name(receiver):
    namespace, _, name = receiver.swift_receiver_state_lender.rpartition('::')
    return (namespace, name)


def swift_state_lender_header(receiver):
    return '"%s.h"' % swift_state_lender_namespace_and_name(receiver)[1]


def swift_trampoline_function(receiver, message):
    return '%sWeakRef::dispatch%s' % (receiver.name, message.name)


# The object the generated C++ dispatches through, and the function it calls on it.
def swift_dispatch_target_and_function(receiver, message):
    if generates_swift_trampoline(receiver, message):
        return ('m_handler.get()', swift_trampoline_function(receiver, message))
    return ('std::addressof(*target)', handler_function(receiver, message))


# How a Swift handler's return value is handed to the C++ completion handler. C++ reply types are
# moved into the handler, except enums, which it takes by value. A primitive reply goes through
# complete(), whose parameter is spelled with the reply's typedef: Swift maps uint64_t to UInt64 by
# name, but the completion handler itself is a template instantiation, whose parameter has the
# canonical type, and that is unsigned long (UInt) on Linux but unsigned long long (UInt64) on Darwin.
def swift_reply_completion_call(receiver, message, reply_variable):
    reply_parameters = message.reply_parameters or []
    if not reply_parameters:
        return 'completionHandler.pointee()'
    if len(reply_parameters) > 1:
        arguments = ['%s%s.%d' % ('' if _complete_takes_by_value(parameter) else 'consuming: ', reply_variable, index) for index, parameter in enumerate(reply_parameters)]
        return 'CompletionHandlers.%s.complete(completionHandler, %s)' % (receiver.name, ', '.join(arguments))
    if swift_primitive_reply_type(message):
        return 'CompletionHandlers.%s.complete(completionHandler, %s)' % (receiver.name, reply_variable)
    if reply_parameters[0].kind.startswith('enum:'):
        return 'completionHandler.pointee(%s)' % reply_variable
    return 'completionHandler.pointee(consuming: %s)' % reply_variable


# How the generated catch of a failed message check replies: with the reply a failed messageCheck(_:orReply:body:)
# carries, as a C++ handler's MESSAGE_CHECK_COMPLETION completes with its own value, or else with the default reply. A
# reply whose type has no Swift name here is always the default reply.
def swift_failed_check_reply_statements(receiver, message):
    default_reply = 'CompletionHandlers.%s.completeWithDefaultReply(completionHandler)' % receiver.name
    reply_parameters = message.reply_parameters or []
    if not reply_parameters:
        return [default_reply]
    try:
        reply_types = [swift_type_name(parameter.type) for parameter in reply_parameters]
    except UnmappableSwiftType:
        return [default_reply]
    reply_type = reply_types[0] if len(reply_types) == 1 else '(%s)' % ', '.join(reply_types)
    return [
        'if let reply = error.reply(as: %s.self) {' % reply_type,
        '    %s' % swift_reply_completion_call(receiver, message, 'reply'),
        '} else {',
        '    %s' % default_reply,
        '}',
    ]


# The reply object a SwiftCompletionHandler message's handler is given: it holds the C++ completion handler, which the
# handler cannot reach, and is isolated to the main actor, where dispatch makes it and C++ constructed the completion
# handler. Calling it sends the reply, once: the call takes the completion handler out, and a second call traps rather
# than call a completion handler that has been called. Dispatch's catch of a failed check replies only if the handler
# has not.
def swift_completion_handler_reply_class(receiver, message, reply_class):
    reply_parameters = message.reply_parameters or []
    try:
        reply_types = [swift_type_name(parameter.type) for parameter in reply_parameters]
    except UnmappableSwiftType as error:
        raise Exception("ERROR: Message %s.%s has '%s', whose reply types must have Swift names: %s" % (receiver.name, message.name, SWIFT_COMPLETION_HANDLER_ATTRIBUTE, error))
    if not reply_types:
        reply_parameter = ''
    elif len(reply_types) == 1:
        reply_parameter = '_ reply: %s' % reply_types[0]
    else:
        reply_parameter = '_ reply: (%s)' % ', '.join(reply_types)
    completion_handler_type = 'CompletionHandlers.%s.%sCompletionHandler' % (receiver.name, message.name)
    result = []
    result.append('@MainActor\n')
    result.append('final class %s {\n' % reply_class)
    result.append('    private var completionHandler: %s?\n' % completion_handler_type)
    result.append('\n')
    result.append('    fileprivate init(_ completionHandler: %s) {\n' % completion_handler_type)
    result.append('        self.completionHandler = completionHandler\n')
    result.append('    }\n')
    result.append('\n')
    result.append('    // Sends the reply, once: a second call traps.\n')
    result.append('    func callAsFunction(%s) {\n' % reply_parameter)
    result.append('        guard let completionHandler = completionHandler.take() else {\n')
    result.append('            preconditionFailure("%s.%s replied twice")\n' % (receiver.name, message.name))
    result.append('        }\n')
    result.append('        %s\n' % swift_reply_completion_call(receiver, message, 'reply'))
    result.append('    }\n')
    result.append('\n')
    result.append('    // Drops the completion handler without replying, as C++ that assigns over a completion handler it has not\n')
    result.append('    // called: the sender gets no reply. A later call traps, as after a reply.\n')
    result.append('    func dropWithoutReplying() {\n')
    result.append('        guard let completionHandler = completionHandler.take() else {\n')
    result.append('            preconditionFailure("%s.%s replied twice")\n' % (receiver.name, message.name))
    result.append('        }\n')
    result.append('        CompletionHandlers.%s.dropWithoutReply(completionHandler)\n' % receiver.name)
    result.append('    }\n')
    result.append('\n')
    result.append('    // Dispatch\'s reply to a message its handler found invalid, unless the handler has replied.\n')
    result.append('    fileprivate func completeIfPending(failing error: InvalidMessage) {\n')
    result.append('        guard let completionHandler = completionHandler.take() else {\n')
    result.append('            return\n')
    result.append('        }\n')
    for statement in swift_failed_check_reply_statements(receiver, message):
        result.append('        %s\n' % statement)
    result.append('    }\n')
    result.append('}\n')
    return result


# Whether a message's Swift handler is given its reply as a value rather than returning it.
def gives_swift_reply_value(message):
    return message.has_attribute(SWIFT_REPLY_VALUE_ATTRIBUTE) or message.has_attribute(CXX_ENCODED_REPLY_ATTRIBUTE)


# Whether a message's Swift reply value, dropped unsent, sends nothing, as a C++ handler's dropped completion handler
# does: the asynchronous reply of a main-thread receiver's SwiftSyncHandler. The others send the default reply.
def drops_unsent_swift_reply_value(receiver, message):
    return message.has_attribute(SWIFT_REPLY_VALUE_ATTRIBUTE) and not (swift_receiver_runs_on_work_queue(receiver) or message.has_attribute(SYNCHRONOUS_ATTRIBUTE))


# How the Invocation of a message that takes Swift types encodes the handler's return value: the value
# itself for a single reply, or each element of the tuple returned for several.
def swift_reply_encoding_statements(message, reply_variable, encoder):
    if message.has_attribute(CXX_ENCODED_REPLY_ATTRIBUTE):
        return []
    reply_parameters = message.reply_parameters or []
    if len(reply_parameters) == 1:
        return ['%s.encode(%s, to: %s)' % (swift_types.swift_coder(reply_parameters[0].type), reply_variable, encoder)]
    return ['%s.encode(%s.%d, to: %s)' % (swift_types.swift_coder(parameter.type), reply_variable, index, encoder) for index, parameter in enumerate(reply_parameters)]


# The function that generated Swift implements to decode a message that takes Swift types, for a receiver with
# 'SwiftImplementation', and call its handler.
def swift_implementation_dispatch_function(receiver, message):
    return 'SwiftDispatch::%s::dispatch%s' % (receiver.name, message.name)


# The C++ parameters of a message's dispatch function, as HandleMessage.h passes them: the receiver, the connection
# unless the message is to a stream and not WantsConnection, the decoder, and the reply encoder if it has a reply.
# A WTF_NONNULL parameter is named, as the generated forwarders name theirs: unnamed, the style checker reads the
# macro as the parameter's name.
def swift_implementation_dispatch_parameters(receiver, message):
    parameters = ['%s* WTF_NONNULL target' % swift_implementation_receiver_class(receiver)]
    is_stream = receiver.has_attribute(STREAM_ATTRIBUTE)
    if not is_stream or message.has_attribute(WANTS_CONNECTION_ATTRIBUTE):
        parameters.append('IPC::%s* WTF_NONNULL receivingConnection' % ('StreamServerConnection' if is_stream else 'Connection'))
    parameters.append('IPC::SwiftDecoder')
    if message.reply_parameters is not None:
        parameters.append('IPC::SwiftReplyEncoder* WTF_NONNULL encoderForReply')
    return parameters


def swift_implementation_messages(receiver):
    return [message for message in receiver.messages if receiver.takes_swift_types(message) and not receiver.dispatches_to_swift_state(message)]


# The Swift class to which generated Swift dispatches the messages that go to a receiver's Swift state, with 'SwiftState='.
def swift_state_dispatch_class(receiver):
    return '%sStateDispatch' % receiver.name


# What a receiver with 'SwiftState=' dispatches a message that goes to its Swift state with: its swift_state_dispatch_class(),
# which the receiver's IPC::SwiftStateDispatch keeps, and the Swift method of it that dispatches the message.
def swift_state_dispatch_target_and_function(receiver, message):
    dispatch_class = '%s::%s' % (receiver.namespace, swift_state_dispatch_class(receiver))
    return '&%s(m_swiftStateDispatch, *this)' % swift_state_dispatch_function(receiver), '%s::dispatch%s' % (dispatch_class, message.name)


# The generated C++ function that gives a receiver's swift_state_dispatch_class(), making it for the first message.
def swift_state_dispatch_function(receiver):
    return '%s%sStateDispatch' % (receiver.name[0].lower(), receiver.name[1:])


def swift_implementation_receiver_class(receiver):
    return '%s::%s' % (receiver.namespace, receiver.name)


def generates_swift_trampoline(receiver, message):
    return bool(receiver.swift_receiver or receiver.swift_receiver_build_enabled_by) and not message.is_async_reply


# The HandleMessage.h function that dispatches a message whose Swift receiver decodes the arguments.
def swift_types_dispatch_function(message, receiver):
    # Only a stream's synchronous reply value outlives the dispatch; otherwise the reply encoder is the one that the
    # synchronous or asynchronous dispatch gives the handler.
    if gives_swift_reply_value(message) and message.has_attribute(SYNCHRONOUS_ATTRIBUTE) and receiver.has_attribute(STREAM_ATTRIBUTE):
        return 'handleSwiftMessageSynchronousWithReplyValue'
    if message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
        return 'handleSwiftMessageSynchronous'
    if message.reply_parameters is not None:
        return 'handleSwiftMessageAsync'
    return 'handleSwiftMessage'


def handler_function_name(message):
    if message.name.startswith('URL'):
        return 'url' + message.name[3:]
    if message.name.startswith('GPU'):
        return 'gpu' + message.name[3:]
    return message.name[0].lower() + message.name[1:]


def handler_function(receiver, message):
    if message.name.startswith('URL') or message.name.startswith('GPU'):
        return '%s::%s' % (receiver.name, handler_function_name(message))
    return '%s::%s' % (receiver.receiver_name if receiver.receiver_name else receiver.name, handler_function_name(message))

def generate_enabled_by(receiver, enabled_by, enabled_by_conjunction):
    conjunction = ' %s ' % (enabled_by_conjunction or '&&')
    return conjunction.join(['sharedPreferences->' + preference[0].lower() + preference[1:] for preference in enabled_by])

def generate_runtime_enablement(receiver, message):
    if not message.enabled_by:
        return
    runtime_enablement = generate_enabled_by(receiver, message.enabled_by, message.enabled_by_conjunction)
    if len(message.enabled_by) > 1:
        return 'sharedPreferences && (%s)' % runtime_enablement
    return 'sharedPreferences && %s' % runtime_enablement


def async_message_statement(receiver, message):
    def append_with_dispatch_function_args_and_particular_target_name(receiver, result, pattern, target_name, dispatched_function):
        if receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE) and message.reply_parameters is not None and not message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
            dispatch_function_args = ['decoder', 'WTF::move(replyHandler)', target_name, '&%s' % dispatched_function]
        else:
            dispatch_function_args = ['decoder', target_name, '&%s' % dispatched_function]
        result.append(pattern % (', '.join(dispatch_function_args)))

    def append_lent_state_dispatch(result):
        # The lender lends the state for the message, and handles it itself if the Swift handler declines it. A message
        # that takes Swift types is decoded by its Swift dispatch, while the state is lent.
        arguments = ['connection', 'decoder', 'm_stateLender', 'm_handler.get()', '&%s' % swift_trampoline_function(receiver, message)]
        if message.has_attribute(SWIFT_MAY_DECLINE_ATTRIBUTE):
            arguments.append('&%s::%s' % (receiver.swift_receiver_state_lender, handler_function_name(message)))
        function = 'handleSwiftTypesMessageWithLentState' if receiver.takes_swift_types(message) else 'handleSwiftMessageWithLentState'
        result.append('        IPC::%s<Messages::%s::%s>(%s);\n' % (function, receiver.name, message.name, ', '.join(arguments)))

    def append_with_dispatch_function_args(receiver, result):
        if receiver.dispatches_to_swift_state(message):
            pattern = '        IPC::%s<Messages::%s::%s>(%s%%s);\n' % (swift_types_dispatch_function(message, receiver), receiver.name, message.name, connection)
            target, function = swift_state_dispatch_target_and_function(receiver, message)
            append_with_dispatch_function_args_and_particular_target_name(receiver, result, pattern, target, function)
            return
        if receiver.is_swift_implementation() and receiver.takes_swift_types(message):
            pattern = '        IPC::%s<Messages::%s::%s>(%s%%s);\n' % (swift_types_dispatch_function(message, receiver), receiver.name, message.name, connection)
            cpp_pattern = '        IPC::%s<Messages::%s::%s>(%s%%s);\n' % (dispatch_function, receiver.name, message.name, connection)
            if_swift_implementation_enabled(receiver, result, lambda x: append_with_dispatch_function_args_and_particular_target_name(receiver, x, pattern, 'this', swift_implementation_dispatch_function(receiver, message)), lambda x: append_with_dispatch_function_args_and_particular_target_name(receiver, x, cpp_pattern, 'this', handler_function(receiver, message)))
            return
        if receiver.swift_receiver_state_lender:
            if_swift_enabled(receiver, result, append_lent_state_dispatch, lambda x: append_with_dispatch_function_args_and_particular_target_name(receiver, x, '        IPC::handleMessage<Messages::%s::%s>(connection, %%s);\n' % (receiver.name, message.name), 'this', handler_function(receiver, message)))
            return
        pattern = '        IPC::%s<Messages::%s::%s>(%s%%s);\n' % (dispatch_function, receiver.name, message.name, connection)
        swift_pattern = pattern
        if receiver.takes_swift_types(message):
            swift_pattern = '        IPC::%s<Messages::%s::%s>(%s%%s);\n' % (swift_types_dispatch_function(message, receiver), receiver.name, message.name, connection)
        swift_target, swift_function = swift_dispatch_target_and_function(receiver, message)
        if_swift_enabled(receiver, result, lambda x: append_with_dispatch_function_args_and_particular_target_name(receiver, x, swift_pattern, swift_target, swift_function), lambda x: append_with_dispatch_function_args_and_particular_target_name(receiver, x, pattern, 'this', handler_function(receiver, message)))

    dispatch_function = 'handleMessage'
    if message.reply_parameters is not None and not message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
        dispatch_function += 'Async'
    if message.has_attribute(CALL_WITH_REPLY_ID_ATTRIBUTE):
        dispatch_function += 'WithReplyID'
    if receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE):
        dispatch_function += 'WithoutUsingIPCConnection'

    connection = 'connection, '
    if receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE):
        connection = ''

    result = []
    message_runtime_enablement = True if message.enabled_by or message.enabled_by_exception else False
    receiver_runtime_enablement = True if receiver.receiver_enabled_by or receiver.receiver_enabled_by_exception else False
    receiver_dispatched_to_webcontent = True if receiver.receiver_dispatched_to == 'WebContent' else False
    if not message_runtime_enablement and not receiver_runtime_enablement and not receiver_dispatched_to_webcontent:
        return '#error "Receiver %s or message %s must be annotated with \'EnabledBy=[FeatureFlag]\' in messages.in file\n' % (receiver.name, message.name)

    runtime_enablement = generate_runtime_enablement(receiver, message)
    if runtime_enablement or message.validator:
        result.append('    if (decoder.messageName() == Messages::%s::%s::name()) {\n' % (receiver.name, message.name))
        if runtime_enablement:
            result.append('        if (!(%s)) {\n' % runtime_enablement)
            result.append('            RELEASE_LOG_ERROR(IPC, "Message %s received by a disabled message endpoint", IPC::description(decoder.messageName()).characters());\n')
            result.append('            decoder.markInvalid();\n')
            result.append('            return;\n')
            result.append('        }\n')
        if message.validator:
            result.append('        if (!%s(decoder)) {\n' % message.validator)
            result.append('            RELEASE_LOG_ERROR(IPC, "Message %s fails validation", IPC::description(decoder.messageName()).characters());\n')
            result.append('            decoder.markInvalid();\n')
            result.append('            return;\n')
            result.append('        }\n')
        append_with_dispatch_function_args(receiver, result)
        result.append('        return;\n')
        result.append('    }\n')
    else:
        result.append('    if (decoder.messageName() == Messages::%s::%s::name()) {\n' % (receiver.name, message.name))
        append_with_dispatch_function_args(receiver, result)
        result.append('        return;\n')
        result.append('    }\n')
    return result


def sync_message_statement(receiver, message):
    dispatch_function = 'handleMessage'
    if message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
        dispatch_function += 'Synchronous'
    elif message.reply_parameters is not None:
        dispatch_function += 'Async'

    maybe_reply_encoder = ", *replyEncoder"
    if receiver.has_attribute(STREAM_ATTRIBUTE):
        maybe_reply_encoder = ''
    elif message.reply_parameters is not None:
        maybe_reply_encoder = ', replyEncoder'

    result = []
    message_runtime_enablement = True if message.enabled_by or message.enabled_by_exception else False
    receiver_runtime_enablement = True if receiver.receiver_enabled_by or receiver.receiver_enabled_by_exception else False
    receiver_dispatched_to_webcontent = True if receiver.receiver_dispatched_to == 'WebContent' else False
    if not message_runtime_enablement and not receiver_runtime_enablement and not receiver_dispatched_to_webcontent:
        return '#error "Receiver %s or message %s must be annotated with \'EnabledBy=[FeatureFlag]\' in messages.in file\n' % (receiver.name, message.name)

    runtime_enablement = generate_runtime_enablement(receiver, message)
    if runtime_enablement:
        result.append('    if (decoder.messageName() == Messages::%s::%s::name() && %s) {\n' % (receiver.name, message.name, runtime_enablement))
    else:
        result.append('    if (decoder.messageName() == Messages::%s::%s::name()) {\n' % (receiver.name, message.name))

    def append_call_with_target_name(result, dispatch_function, target_name, dispatched_function):
        result.append('        IPC::%s<Messages::%s::%s>(connection, decoder%s, %s, &%s);\n' % (dispatch_function, receiver.name, message.name, maybe_reply_encoder, target_name, dispatched_function))

    swift_dispatch_function = swift_types_dispatch_function(message, receiver) if receiver.takes_swift_types(message) else dispatch_function
    swift_target, swift_function = swift_dispatch_target_and_function(receiver, message)
    if receiver.dispatches_to_swift_state(message):
        append_call_with_target_name(result, swift_dispatch_function, *swift_state_dispatch_target_and_function(receiver, message))
    elif receiver.is_swift_implementation() and receiver.takes_swift_types(message):
        if_swift_implementation_enabled(receiver, result, lambda x: append_call_with_target_name(x, swift_dispatch_function, 'this', swift_implementation_dispatch_function(receiver, message)), lambda x: append_call_with_target_name(x, dispatch_function, 'this', handler_function(receiver, message)))
    else:
        if_swift_enabled(receiver, result, lambda x: append_call_with_target_name(x, swift_dispatch_function, swift_target, swift_function), lambda x: append_call_with_target_name(x, dispatch_function, 'this', handler_function(receiver, message)), )
    result.append('        return;\n')
    result.append('    }\n')
    return result


def class_template_headers(template_string):
    template_string = template_string.strip()

    class_template_types = {
        'WebCore::RectEdges': {'headers': ['<WebCore/RectEdges.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::expected': {'headers': ['<expected>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'HashCountedSet': {'headers': ['<wtf/HashCountedSet.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'HashMap': {'headers': ['<wtf/HashMap.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'HashSet': {'headers': ['<wtf/HashSet.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'KeyValuePair': {'headers': ['<wtf/KeyValuePair.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'Markable': {'headers': ['<wtf/Markable.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'OptionSet': {'headers': ['<wtf/OptionSet.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'Vector': {'headers': ['<wtf/Vector.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::array': {'headers': ['<array>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::optional': {'headers': ['<optional>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::pair': {'headers': ['<utility>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::span': {'headers': ['<span>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::tuple': {'headers': ['<tuple>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'Variant': {'headers': ['<wtf/Variant.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'IPC::ArrayReferenceTuple': {'headers': ['"ArrayReferenceTuple.h"'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'IPC::Untrusted': {'headers': ['"Untrusted.h"'], 'argument_coder_headers': ['"Untrusted.h"']},
        'Ref': {'headers': ['<wtf/Ref.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'RefPtr': {'headers': ['<wtf/RefCounted.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'RetainPtr': {'headers': ['<wtf/RetainPtr.h>'], 'argument_coder_headers': []},
        'UniqueRef': {'headers': ['<wtf/UniqueRef.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'WebCore::ProcessQualified': {'headers': ['<WebCore/ProcessQualified.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'std::unique_ptr': {'headers': ['<memory>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
        'FixedVector': {'headers': ['<wtf/FixedVector.h>'], 'argument_coder_headers': ['"ArgumentCoders.h"']},
    }

    match = re.match('(?P<template_name>.+?)<(?P<parameter_string>.+)>', template_string)
    if not match:
        return {'header_infos': [], 'types': [template_string]}

    template_name = match.groupdict()['template_name']
    if template_name not in class_template_types:
        sys.stderr.write("Error: no class template type is defined for '%s'\n" % (template_string))
        sys.exit(1)

    header_infos = [class_template_types[template_name]]
    types = []

    for parameter in parser.split_parameters_string(match.groupdict()['parameter_string']):
        parameter_header_infos_and_types = class_template_headers(parameter)

        header_infos += parameter_header_infos_and_types['header_infos']
        types += parameter_header_infos_and_types['types']

    return {'header_infos': header_infos, 'types': types}


def argument_coder_headers_for_type(type):
    header_infos_and_types = class_template_headers(type)

    special_cases = {
        'IPC::Connection::Handle': '"Connection.h"',
        'IPC::Signal': '"IPCEvent.h"',
        'String': '"ArgumentCoders.h"',
        'WebKit::ScriptMessageHandlerHandle': '"WebScriptMessageHandler.h"',
    }

    headers = []
    for header_info in header_infos_and_types['header_infos']:
        headers += header_info['argument_coder_headers']

    for type in header_infos_and_types['types']:
        if type in special_cases:
            headers.append(special_cases[type])

    return headers


def headers_for_type(type, for_implementation_file=False):
    header_infos_and_types = class_template_headers(type)

    special_cases = {
        'CGRendererColorData': ['<WebCore/CGRendererSwiftBridge.h>'],
        'CGRendererColorValue': ['<WebCore/CGRendererSwiftBridge.h>'],
        'CGRendererShadowValues': ['<WebCore/CGRendererSwiftBridge.h>'],
        'CVPixelBufferRef': ['<WebCore/CVUtilities.h>'],
        'GCGLint': ['<WebCore/GraphicsTypesGL.h>'],
        'GenericPromise::Result': ['<wtf/NativePromise.h>'],
        'Inspector::EmulationOverrides': ['<WebCore/EmulationOverrides.h>'],
        'Inspector::ExtensionAppearance': ['"InspectorExtensionTypes.h"'],
        'Inspector::ExtensionError': ['"InspectorExtensionTypes.h"'],
        'Inspector::ExtensionTabID': ['"InspectorExtensionTypes.h"'],
        'Inspector::FrameResource': ['<WebCore/InspectorResourceUtilities.h>'],
        'Inspector::FrameResourceData': ['<WebCore/InspectorResourceUtilities.h>'],
        'Inspector::FrontendChannel::ConnectionType': ['<JavaScriptCore/InspectorFrontendChannel.h>'],
        'Inspector::InitiatorData': ['<WebCore/InspectorResourceUtilities.h>'],
        'Inspector::InspectorTargetType': ['<JavaScriptCore/InspectorTarget.h>'],
        'Inspector::InspectorURLPattern': ['<WebCore/NetworkInterception.h>'],
        'Inspector::InterceptPattern': ['<WebCore/NetworkInterception.h>'],
        'Inspector::NetworkInterceptOwner': ['<WebCore/NetworkInterception.h>'],
        'Inspector::NetworkInterception': ['<WebCore/NetworkInterception.h>'],
        'Inspector::NetworkInterceptionAction': ['<WebCore/NetworkInterception.h>'],
        'Inspector::NetworkInterceptionErrorType': ['<WebCore/NetworkInterception.h>'],
        'Inspector::NetworkInterceptionPhase': ['<WebCore/NetworkInterception.h>'],
        'Inspector::NetworkInterceptionResolution': ['<WebCore/NetworkInterception.h>'],
        'Inspector::RequestExtras': ['<WebCore/InspectorResourceUtilities.h>'],
        'Inspector::ResourceType': ['<WebCore/InspectorResourceType.h>'],
        'Inspector::SearchMatch': ['<WebCore/InspectorResourceUtilities.h>'],
        'Inspector::SearchResult': ['<WebCore/InspectorResourceUtilities.h>'],
        'IPC::AsyncReplyID': ['"Connection.h"'],
        'IPC::MessageName': ['"MessageNames.h"'],
        'IPC::Signal': ['"IPCEvent.h"'],
        'IPC::Semaphore': ['"IPCSemaphore.h"'],
        'IPC::StreamServerConnectionHandle': ['"StreamServerConnection.h"'],
        'JSC::MessageLevel': ['<JavaScriptCore/ConsoleTypes.h>'],
        'JSC::MessageSource': ['<JavaScriptCore/ConsoleTypes.h>'],
        'JSC::MessageType': ['<JavaScriptCore/ConsoleTypes.h>'],
        'MachSendRight': ['<wtf/MachSendRight.h>'],
        'MachSendRightAnnotated': ['<wtf/MachSendRightAnnotated.h>'],
        'MediaTime': ['<wtf/MediaTime.h>'],
        'MonotonicTime': ['<wtf/MonotonicTime.h>'],
        'PAL::SessionID': ['<pal/SessionID.h>'],
        'PAL::UserInterfaceIdiom': ['<pal/system/ios/UserInterfaceIdiom.h>'],
        'PlatformXR::AnchorIdentifier': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::CompositionLayerType': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::DeviceLayer': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::FrameData': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::HitTestOptions': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::HitTestSource': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::LayerHandle': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::LayerInfo': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::LayerLayout': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::Pose': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::LayerUpdateMode': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::Layout': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::RateMapDescription': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::ReferenceSpaceType': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::RequestData': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::SessionFeature': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::SessionMode': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::TransientInputHitTestOptions': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::TransientInputHitTestSource': ['<WebCore/PlatformXR.h>'],
        'PlatformXR::VisibilityState': ['<WebCore/PlatformXR.h>'],
        'Seconds': ['<wtf/Seconds.h>'],
        'String': ['<wtf/text/WTFString.h>'],
        'std::monostate': [],
        'URL': ['<wtf/URLHash.h>'],
        'WTF::GenericPromise::Result': ['<wtf/NativePromise.h>'],
        'WTF::UUID': ['<wtf/UUID.h>'],
        'WallTime': ['<wtf/WallTime.h>'],
        'WebCore::AXDebugInfo': ['<WebCore/AXObjectTypes.h>'],
        'WebCore::ActivityStateForCPUSampling': ['<WebCore/ActivityState.h>'],
        'WebCore::AccessibilityMode': ['<WebCore/AXObjectTypes.h>'],
        'WebCore::AccessibilityRemoteToken': ['<WebCore/AccessibilityRemoteToken.h>'],
        'WebCore::AccessibilitySearchCriteriaIPC': ['<WebCore/AXSearchManager.h>'],
        'WebCore::AriaNotifyData': ['<WebCore/AXAnnouncementTypes.h>'],
        'WebCore::LiveRegionAnnouncementData': ['<WebCore/AXAnnouncementTypes.h>'],
        'WebCore::AlternativeTextType': ['<WebCore/AlternativeTextClient.h>'],
        'WebCore::ApplyTrackingPrevention': ['<WebCore/TrackingPreventionTypes.h>'],
        'WebCore::AttachmentAssociatedElementType': ['<WebCore/AttachmentAssociatedElement.h>'],
        'WebCore::AttributedStringTextListID': ['<WebCore/AttributedString.h>'],
        'WebCore::AttributedStringTextTableID': ['<WebCore/AttributedString.h>'],
        'WebCore::AttributedStringTextTableBlockID': ['<WebCore/AttributedString.h>'],
        'WebCore::AudioInfo': ['<WebCore/TrackInfo.h>'],
        'WebCore::AudioSessionCategory': ['<WebCore/AudioSession.h>'],
        'WebCore::AudioSessionMode': ['<WebCore/AudioSession.h>'],
        'WebCore::AudioSessionRoutingArbitrationClient::DefaultRouteChanged': ['<WebCore/AudioSession.h>'],
        'WebCore::AudioSessionRoutingArbitrationError': ['<WebCore/AudioSession.h>'],
        'WebCore::AudioSessionMayResume': ['<WebCore/AudioSession.h>'],
        'WebCore::AudioSessionSoundStageSize': ['<WebCore/AudioSession.h>'],
        'WebCore::AutocorrectionResponse': ['<WebCore/AlternativeTextClient.h>'],
        'WebCore::AutoplayEventFlags': ['<WebCore/AutoplayEvent.h>'],
        'WebCore::BackForwardFrameItemIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::BackForwardFrameItemIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/BackForwardFrameItemIdentifier.h>', '<wtf/ObjectIdentifier.h>'],
        'WebCore::BackForwardItemIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::BackForwardItemIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/BackForwardItemIdentifier.h>', '<wtf/ObjectIdentifier.h>'],
        'WebCore::BlendMode': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::BlockPresentationIntent': ['<WebCore/FontAttributes.h>'],
        'WebCore::BrowsingContextGroupSwitchDecision': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::NavigationResponseProcessSwapReason': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::CaptionUserPreferencesDisplayMode': ['<WebCore/CaptionUserPreferences.h>'],
        'WebCore::CaptureSourceError': ['<WebCore/RealtimeMediaSource.h>'],
        'WebCore::CaretAnimatorType': ['<WebCore/CaretAnimator.h>'],
        'WebCore::CDMInstanceSessionLoadFailure': ['<WebCore/CDMInstanceSession.h>'],
        'WebCore::CDMInstanceSuccessValue': ['<WebCore/CDMInstanceSession.h>'],
        'WebCore::CDMInstanceAllowDistinctiveIdentifiers': ['<WebCore/CDMInstanceSession.h>'],
        'WebCore::CDMInstanceAllowPersistentState': ['<WebCore/CDMInstanceSession.h>'],
        'WebCore::CDMInstanceHDCPStatus': ['<WebCore/CDMInstanceSession.h>'],
        'WebCore::CDMPrivateLocalStorageAccess': ['<WebCore/CDMPrivate.h>'],
        'WebCore::COEPDisposition': ['<WebCore/CrossOriginEmbedderPolicy.h>'],
        'WebCore::ColorSchemePreference': ['<WebCore/DocumentLoader.h>'],
        'WebCore::CompositeMode': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::CompositeOperator': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::CryptoKey::Data': ['<WebCore/CryptoKey.h>'],
        'WebCore::COOPDisposition': ['<WebCore/CrossOriginOpenerPolicy.h>'],
        'WebCore::CreateNewGroupForHighlight': ['<WebCore/AppHighlight.h>'],
        'WebCore::CrossOriginOpenerPolicyValue': ['<WebCore/CrossOriginOpenerPolicy.h>'],
        'WebCore::CrossSiteNavigationDataTransferFlag': ['<WebCore/CrossSiteNavigationDataTransfer.h>'],
        'WebModel::Float3': ['"Float3.h"'],
        'WebModel::Float4x4': ['"Float4x4.h"'],
        'WebModel::SkinningData': ['"ModelTypes.h"'],
        'WebModel::BlendShapeData': ['"ModelTypes.h"'],
        'WebModel::RenormalizationData': ['"ModelTypes.h"'],
        'WebModel::DeformationData': ['"ModelTypes.h"'],
        'WebModel::MeshDescriptor': ['"ModelTypes.h"'],
        'WebModel::UpdateMeshDescriptor': ['"ModelTypes.h"'],
        'WebModel::ImageAsset': ['"ModelTypes.h"'],
        'WebModel::ImageAssetSwizzle': ['"ModelTypes.h"'],
        'WebModel::UpdateTextureDescriptor': ['"ModelTypes.h"'],
        'WebModel::UpdateMaterialDescriptor': ['"ModelTypes.h"'],
        'WebModel::TypedResourceId': ['"ModelTypes.h"'],
        'WebModel::PortalContentSource': ['"ModelTypes.h"'],
        'WebModel::MeshPart': ['"ModelTypes.h"'],
        'WebModel::VertexAttributeFormat': ['"ModelTypes.h"'],
        'WebModel::VertexLayout': ['"ModelTypes.h"'],
        'WebCore::DiagnosticLoggingDictionary': ['<WebCore/DiagnosticLoggingClient.h>'],
        'WebCore::DiagnosticLoggingDomain': ['<WebCore/DiagnosticLoggingDomain.h>'],
        'WebCore::DictationContext': ['<WebCore/DictationContext.h>'],
        'WebCore::DMABufBufferAttributes': ['<WebCore/DMABufBufferAttributes.h>'],
        'WebCore::DocumentMarkerLineStyle': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::DocumentMarkerLineStyleMode': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::DocumentSyncSerializationData': ['<WebCore/DocumentSyncData.h>'],
        'WebCore::DOMCacheIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::DOMCacheEngine::CacheIdentifierOrError': ['<WebCore/DOMCacheEngine.h>'],
        'WebCore::DOMCacheEngine::RemoveCacheIdentifierOrError': ['<WebCore/DOMCacheEngine.h>'],
        'WebCore::DOMPasteAccessCategory': ['<WebCore/DOMPasteAccess.h>'],
        'WebCore::DOMPasteAccessResponse': ['<WebCore/DOMPasteAccess.h>'],
        'WebCore::DragApplicationFlags': ['<WebCore/DragData.h>'],
        'WebCore::DragEventTargetData': ['<WebCore/DragEventTargetData.h>'],
        'WebCore::DragHandlingMethod': ['<WebCore/DragActions.h>'],
        'WebCore::DragOperation': ['<WebCore/DragActions.h>'],
        'WebCore::DragSourceAction': ['<WebCore/DragActions.h>'],
        'WebCore::DynamicRangeMode': ['<WebCore/PlatformScreen.h>'],
        'WebCore::ElementAnimationContext': ['<WebCore/ElementAnimationContext.h>'],
        'WebCore::ElementContext': ['<WebCore/ElementContext.h>'],
        'WebCore::EncryptionBoxType': ['<WebCore/TrackInfo.h>'],
        'WebCore::EventMakesGamepadsVisible': ['<WebCore/GamepadProviderClient.h>'],
        'WebCore::ExceptionDetails': ['<WebCore/JSDOMExceptionHandling.h>'],
        'WebCore::FontInternalAttributes': ['<WebCore/Font.h>'],
        'WebCore::FileChooserSettings': ['<WebCore/FileChooser.h>'],
        'WebCore::FillLightMode': ['<WebCore/FillLightMode.h>'],
        'WebCore::FindSelectionInFrame': ['<WebCore/Page.h>'],
        'WebCore::FileSystemHandleGlobalIdentifier': ['<WebCore/FileSystemHandleGlobalIdentifier.h>'],
        'WebCore::FirstPartyWebsiteDataRemovalMode': ['<WebCore/TrackingPreventionTypes.h>'],
        'WebCore::FontChanges': ['<WebCore/FontAttributeChanges.h>'],
        'WebCore::FontPlatformDataAttributes': ['<WebCore/FontPlatformData.h>'],
        'WebCore::FontCustomPlatformSerializedData': ['<WebCore/FontCustomPlatformData.h>'],
        'WebCore::FontSmoothingMode': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::FoundElementInRemoteFrame': ['<WebCore/FocusControllerTypes.h>'],
        'WebCore::FragmentedSharedBuffer': ['<WebCore/SharedBuffer.h>'],
        'WebCore::AXFrameGeometry': ['<WebCore/AXObjectTypes.h>'],
        'WebCore::FrameGeometryUpdate': ['<WebCore/FrameGeometrySyncData.h>'],
        'WebCore::AXRemoteFrameSelectedTextChange': ['<WebCore/AXObjectTypes.h>'],
        'WebCore::FrameIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::FrameLoadType': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::FrameTreeSyncSerializationData': ['<WebCore/FrameTreeSyncData.h>'],
        'WebCore::FloatBoxExtent': ['"PageClient.h"'],
        'WebCore::FromDownloadAttribute': ['<WebCore/LocalFrameLoaderClient.h>'],
        'WebCore::GCGLExtension': ['<WebCore/GCGLExtension.h>'],
        'WebCore::GenericCueData': ['<WebCore/InbandGenericCue.h>'],
        'WebCore::GlyphBufferAdvance': ['<WebCore/GlyphBufferMembers.h>'],
        'WebCore::GlyphBufferGlyph': ['<WebCore/GlyphBufferMembers.h>'],
        'WebCore::GrammarDetail': ['<WebCore/TextCheckerClient.h>'],
        'WebCore::GlyphBufferAdvance': ['<WebCore/GlyphBufferMembers.h>'],
        'WebCore::GlyphBufferGlyph': ['<WebCore/GlyphBufferMembers.h>'],
        'WebCore::GraphicsContextGL::ExternalImageSource': ['<WebCore/GraphicsContextGL.h>'],
        'WebCore::GraphicsContextGL::ExternalSyncSource': ['<WebCore/GraphicsContextGL.h>'],
        'WebCore::GCGLAttribActiveInfo': ['<WebCore/GraphicsContextGLActiveInfo.h>'],
        'WebCore::GCGLUniformActiveInfo': ['<WebCore/GraphicsContextGLActiveInfo.h>'],
        'WebCore::GCGLTransformFeedbackActiveInfo': ['<WebCore/GraphicsContextGLActiveInfo.h>'],
        'WebCore::GraphicsContextGLFlipY': ['<WebCore/GraphicsContextGL.h>'],
        'WebCore::GraphicsContextGLSimulatedEventForTesting': ['<WebCore/GraphicsContextGL.h>'],
        'WebCore::GraphicsContextGLSurfaceBuffer': ['<WebCore/GraphicsContextGL.h>'],
        'WebCore::GraphicsContextGLVideoUploadRecord': ['<WebCore/GraphicsContextGL.h>'],
        'WebCore::GraphicsDropShadow': ['<WebCore/GraphicsStyle.h>'],
        'WebCore::GraphicsLayerKeyframeValueList': ['<WebCore/GraphicsLayerKeyframeValueList.h>'],
        'WebCore::HasAvailableTargets': ['<WebCore/MediaSessionHelperIOS.h>'],
        'WebCore::HasInsecureContent': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::HasUserGestureOrNoUserGestureRequired': ['<WebCore/DocumentStorageAccess.h>'],
        'WebCore::Headroom': ['<WebCore/ImageTypes.h>'],
        'WebCore::HighlightRequestOriginatedInApp': ['<WebCore/AppHighlight.h>'],
        'WebCore::HighlightVisibility': ['<WebCore/HighlightVisibility.h>'],
        'WebCore::IFrameUnloadReason': ['<WebCore/LocalFrameLoaderClient.h>'],
        'WebCore::InterpolationQuality': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::ImageBufferTransferHandle': ['<WebCore/ImageBuffer.h>'],
        'WebCore::ImageBufferParameters': ['<WebCore/ImageBuffer.h>'],
        'WebCore::ImageDecoderFrameInfo': ['<WebCore/ImageDecoder.h>'],
        'WebCore::ImageDecodingError': ['<WebCore/ImageUtilities.h>'],
        'WebCore::InbandTextTrackPrivateMode': ['<WebCore/InbandTextTrackPrivate.h>'],
        'WebCore::IncludeSecureCookies': ['<WebCore/CookieJar.h>'],
        'WebCore::IndexIDToIndexKeyMap': ['<WebCore/IndexKey.h>'],
        'WebCore::IndexedDB::ObjectStoreOverwriteMode': ['<WebCore/IndexedDB.h>'],
        'WebCore::InheritedFrameState': ['<WebCore/AXObjectTypes.h>'],
        'WebCore::InputMode': ['<WebCore/InputMode.h>'],
        'WebCore::InspectorBackendClientDeveloperPreference': ['<WebCore/InspectorBackendClient.h>'],
        'WebCore::InspectorFrontendClientAppearance': ['<WebCore/InspectorFrontendClient.h>'],
        'WebCore::InspectorFrontendClientSaveData': ['<WebCore/InspectorFrontendClient.h>'],
        'WebCore::InspectorOverlayHighlight': ['<WebCore/InspectorOverlay.h>'],
        'WebCore::InteractiveModelElementHitTestResult': ['<WebCore/InteractiveModelElementHitTestResult.h>'],
        'WebCore::IsLoggedIn': ['<WebCore/IsLoggedIn.h>'],
        'WebCore::IDBResourceObjectIdentifier': ['<WebCore/IDBResourceIdentifier.h>'],
        'WebCore::ISOWebVTTCue': ['<WebCore/ISOVTTCue.h>'],
        'WebCore::KeypressCommand': ['<WebCore/KeyboardEvent.h>'],
        'WebCore::LastKnownMousePositionSource': ['<WebCore/EventHandler.h>'],
        'WebCore::LastNavigationWasAppInitiated': ['<WebCore/ServiceWorkerClientData.h>'],
        'WebCore::LegacyCDMSessionClient::MediaKeyErrorCode': ['<WebCore/LegacyCDMSession.h>'],
        'WebCore::LineCap': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::LineJoin': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::PackedColor::RGBA': ['<WebCore/ColorTypes.h>'],
        'WebCore::PaginationMode': ['<WebCore/Pagination.h>'],
        'WebCore::ImageBufferTransferIdentifier': ['<WebCore/ImageBufferTransferIdentifier.h>'],
        'WebCore::PlaceholderRenderingContextIdentifier': ['<WebCore/PlaceholderRenderingContextIdentifier.h>'],
        'WebCore::RemotePlaceholderRenderingContextIdentifier': ['<WebCore/PlaceholderRenderingContextIdentifier.h>'],
        'WebCore::PlatformLayerIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::PlatformMediaSessionRemoteControlCommandType': ['<WebCore/PlatformMediaSession.h>'],
        'WebCore::PlatformMediaSessionRemoteCommandArgument': ['<WebCore/PlatformMediaSession.h>'],
        'WebCore::PlayingToAutomotiveHeadUnit': ['<WebCore/MediaSessionHelperIOS.h>'],
        'WebCore::PlaybackSessionModelExternalPlaybackTargetType': ['<WebCore/PlaybackSessionModel.h>'],
        'WebCore::QualifiedMediaSessionIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/MediaSessionIdentifier.h>', '<wtf/ObjectIdentifier.h>'],
        'WebCore::QualifiedPageIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/PageIdentifier.h>', '<wtf/ObjectIdentifier.h>'],
        'WebCore::LockBackForwardList': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::MediaPlaybackTargetMockState': ['<WebCore/MediaPlaybackTargetMock.h>'],
        'WebCore::MediaPlayerBufferingPolicy': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerMediaEngineIdentifier': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerPitchCorrectionAlgorithm': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerPreload': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerSupportsType': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerVideoGravity': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerViewportVisibility': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaEngineSupportParameters': ['<WebCore/MediaPlayer.h>'],
        'WebCore::MediaPlayerLoadOptions': ['<WebCore/MediaPlayer.h>'],
        'WebCore::MediaPlayerReadyState': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaPlayerSoundStageSize': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::MediaProducerMediaCaptureKind': ['<WebCore/MediaProducer.h>'],
        'WebCore::MediaProducerMediaState': ['<WebCore/MediaProducer.h>'],
        'WebCore::MediaProducerMutedState': ['<WebCore/MediaProducer.h>'],
        'WebCore::MediaPromise::Result': ['<WebCore/MediaPromiseTypes.h>'],
        'WebCore::MediaSamplesBlock::MediaSampleItem': ['<WebCore/MediaSample.h>'],
        'WebCore::MediaSessionRestriction': ['<WebCore/PlatformMediaSessionTypes.h>'],
        'WebCore::MediaSessionRestrictions': ['<WebCore/PlatformMediaSessionTypes.h>'],
        'WebCore::MediaSettingsRange': ['<WebCore/MediaSettingsRange.h>'],
        'WebCore::MediaSourcePrivateAddStatus': ['<WebCore/MediaSourcePrivate.h>'],
        'WebCore::MediaSourcePrivateEndOfStreamStatus': ['<WebCore/MediaSourcePrivate.h>'],
        'WebCore::MediaSourceReadyState': ['<WebCore/MediaSourcePrivate.h>'],
        'WebCore::MediaTimePromise::Result': ['<WebCore/MediaPromiseTypes.h>'],
        'WebCore::MessagePortChannelProvider::HasActivity': ['<WebCore/MessagePortChannelProvider.h>'],
        'WebCore::ModalContainerControlType': ['<WebCore/ModalContainerTypes.h>'],
        'WebCore::ModalContainerDecision': ['<WebCore/ModalContainerTypes.h>'],
        'WebCore::ModelSceneGraphAsTextOptions': ['<WebCore/ModelPlayer.h>'],
        'WebCore::MouseEventPolicy': ['<WebCore/DocumentLoader.h>'],
        'WebCore::NavigationIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::NavigationIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/NavigationIdentifier.h>', '<wtf/ObjectIdentifier.h>'],
        'WebCore::NetworkTransactionInformation': ['<WebCore/NetworkLoadInformation.h>'],
        'WebCore::NavigationUpgradeToHTTPSBehavior': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::NowPlayingMetadata': ['<WebCore/NowPlayingInfo.h>'],
        'WebCore::NowPlayingCandidateState': ['<WebCore/NowPlayingInfo.h>'],
        'WebCore::OpaqueOriginIdentifier': ['<WebCore/SecurityOriginData.h>'],
        'WebCore::PasteboardCustomData': ['<WebCore/Pasteboard.h>'],
        'WebCore::PasteboardBuffer': ['<WebCore/Pasteboard.h>'],
        'WebCore::PasteboardImage': ['<WebCore/Pasteboard.h>'],
        'WebCore::PasteboardURL': ['<WebCore/Pasteboard.h>'],
        'WebCore::PasteboardWebContent': ['<WebCore/Pasteboard.h>'],
        'WebCore::PathArc': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PathArcColorThickness': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PathClosedArc': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PathDataBezierCurve': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PathDataLine': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PathDataLineColorThickness': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PathDataQuadCurve': ['<WebCore/PathSegmentData.h>'],
        'WebCore::PatternParameters': ['<WebCore/Pattern.h>'],
        'WebCore::PixelFormat': ['<WebCore/ImageBufferBackend.h>'],
        'WebCore::PhotoCapabilitiesOrError': ['<WebCore/RealtimeMediaSource.h>'],
        'WebCore::PlatformTextTrackData': ['<WebCore/PlatformTextTrack.h>'],
        'WebCore::PlatformEventModifier': ['<WebCore/PlatformEvent.h>'],
        'WebCore::PlatformMediaSessionMediaType': ['<WebCore/PlatformMediaSessionTypes.h>'],
        'WebCore::PlatformWheelEventPhase': ['<WebCore/PlatformWheelEvent.h>'],
        'WebCore::PlaybackSessionModelPlaybackState': ['<WebCore/PlaybackSessionModel.h>'],
        'WebCore::PlaybackTargetClientContextID': ['<WebCore/PlaybackTargetClientContextIdentifier.h>'],
        'WebCore::PluginInfo': ['<WebCore/PluginData.h>'],
        'WebCore::PolicyAction': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::PortalActionKind': ['<WebCore/PortalAction.h>'],
        'WebCore::PortalHostedLayer': ['<WebCore/PortalTransform.h>'],
        'WebCore::NonSerializedDataIdentifier': ['<WebCore/NonSerializedDataIdentifier.h>'],
        'WebCore::PreserveResolution': ['<WebCore/ImageBufferBackend.h>'],
        'WebCore::ProcessIdentifier': ['<WebCore/ProcessIdentifier.h>'],
        'WebCore::PushSubscriptionIdentifier': ['<WebCore/PushSubscriptionIdentifier.h>'],
        'WebCore::PixelBufferSourceView': ['<WebCore/PixelBuffer.h>'],
        'WebCore::ReasonForDismissingAlternativeText': ['<WebCore/AlternativeTextClient.h>'],
        'WebCore::RecentSearch': ['<WebCore/SearchPopupMenu.h>'],
        'WebCore::RedEyeReduction': ['<WebCore/RedEyeReduction.h>'],
        'WebCore::ResourceResponseSource': ['<WebCore/ResourceResponseBase.h>'],
        'WebCore::RestoredFromBackForwardCache': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::ReloadOption': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::RenderAsTextFlag': ['<WebCore/RenderTreeAsText.h>'],
        'WebCore::RenderingPurpose': ['<WebCore/RenderingMode.h>'],
        'WebCore::RequestStorageAccessResult': ['<WebCore/DocumentStorageAccess.h>'],
        'WebCore::RequiresClipToRect': ['<WebCore/GraphicsContext.h>'],
        'WebCore::RequiresScriptTrackingPrivacy': ['<WebCore/TrackingPreventionTypes.h>'],
        'WebCore::RouteSharingPolicy': ['<WebCore/AudioSession.h>'],
        'WebCore::RubberBandingBehavior': ['<WebCore/ScrollTypes.h>'],
        'WebCore::SameSiteStrictEnforcementEnabled': ['<WebCore/TrackingPreventionTypes.h>'],
        'WebCore::SamplesRendererTrackIdentifier':  ['<WebCore/AudioVideoRenderer.h>'],
        'WebCore::ScriptExecutionContextIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/ScriptExecutionContextIdentifier.h>', '<wtf/ObjectIdentifier.h>'],
        'WebCore::ScriptTrackingPrivacyFlag': ['<WebCore/ScriptTrackingPrivacyCategory.h>'],
        'WebCore::ScopedResourceLoaderIdentifier': ['<WebCore/ProcessQualified.h>', '<WebCore/ResourceLoaderIdentifier.h>'],
        'WebCore::ScheduleLocationChangeResult': ['<WebCore/NavigationScheduler.h>'],
        'WebCore::ScrollUpdate': ['<WebCore/ScrollingCoordinatorTypes.h>'],
        'WebCore::ScrollRequestIdentifier': ['<WebCore/ScrollingCoordinatorTypes.h>'],
        'WebCore::ScrollRectToVisibleOptions': ['<WebCore/RenderLayer.h>'],
        'WebCore::ScrollbarMode': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollbarOverlayStyle': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollbarStyle': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollDirection': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollIsAnimated': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollGranularity': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollPinningBehavior': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollbarOrientation': ['<WebCore/ScrollTypes.h>'],
        'WebCore::ScrollingNodeIdentifier': ['"GeneratedSerializers.h"'],
        'WebCore::SecurityPolicyViolationEventInit': ['<WebCore/SecurityPolicyViolationEvent.h>'],
        'WebCore::SeekTarget': ['<WebCore/MediaPlayer.h>'],
        'WebCore::SelectionDirection': ['<WebCore/VisibleSelection.h>'],
        'WebCore::SelectionGeometry': ['"EditorState.h"'],
        'WebCore::ServiceWorkerIsInspectable': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ServiceWorkerJobIdentifier': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ServiceWorkerOrClientData': ['<WebCore/ServiceWorkerTypes.h>', '<WebCore/ServiceWorkerClientData.h>', '<WebCore/ServiceWorkerData.h>'],
        'WebCore::ServiceWorkerOrClientIdentifier': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ServiceWorkerRegistrationIdentifier': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ServiceWorkerRegistrationState': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ServiceWorkerState': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ShapeDetection::BarcodeDetectorOptions': ['<WebCore/BarcodeDetectorOptionsInterface.h>'],
        'WebCore::ShapeDetection::BarcodeFormat': ['<WebCore/BarcodeFormatInterface.h>'],
        'WebCore::ShapeDetection::DetectedBarcode': ['<WebCore/DetectedBarcodeInterface.h>'],
        'WebCore::ShapeDetection::DetectedFace': ['<WebCore/DetectedFaceInterface.h>'],
        'WebCore::ShapeDetection::DetectedText': ['<WebCore/DetectedTextInterface.h>'],
        'WebCore::ShapeDetection::FaceDetectorOptions': ['<WebCore/FaceDetectorOptionsInterface.h>'],
        'WebCore::ShareableResourceHandle': ['<WebCore/ShareableResource.h>'],
        'WebCore::SharedWorkerObjectIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::ShareDataWithParsedURL': ['<WebCore/ShareData.h>'],
        'WebCore::ShouldContinuePolicyCheck': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::ShouldDiscardAlpha': ['<WebCore/GraphicsContext.h>'],
        'WebCore::ShouldFocusElement': ['<WebCore/FocusControllerTypes.h>'],
        'WebCore::ShouldGoToHistoryItem': ['<WebCore/LocalFrameLoaderClient.h>'],
        'WebCore::ShouldNotifyWhenResolved': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::ShouldPause': ['<WebCore/MediaSessionHelperIOS.h>'],
        'WebCore::ShouldSample': ['<WebCore/DiagnosticLoggingClient.h>'],
        'WebCore::SourceBufferAppendMode': ['<WebCore/SourceBufferPrivate.h>'],
        'WebCore::SourceBufferEvictionData': ['<WebCore/SourceBufferPrivateClient.h>'],
        'WebCore::StageModeOperation': ['<WebCore/StageModeOperations.h>'],
        'WebCore::StorageAccessPromptWasShown': ['<WebCore/DocumentStorageAccess.h>'],
        'WebCore::StorageAccessScope': ['<WebCore/DocumentStorageAccess.h>'],
        'WebCore::StorageAccessWasGranted': ['<WebCore/DocumentStorageAccess.h>'],
        'WebCore::StrokeStyle': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::SupportedPluginIdentifier': ['<WebCore/PluginData.h>'],
        'WebCore::SupportsAirPlayVideo': ['<WebCore/MediaSessionHelperIOS.h>'],
        'WebCore::SuspendedUnderLock': ['<WebCore/MediaSessionHelperIOS.h>'],
        'WebCore::SWServerConnectionIdentifier': ['<WebCore/ServiceWorkerTypes.h>'],
        'WebCore::TargetedElementAdjustment': ['<WebCore/ElementTargetingTypes.h>'],
        'WebCore::TargetedElementInfo': ['<WebCore/ElementTargetingTypes.h>'],
        'WebCore::TargetedElementRequest': ['<WebCore/ElementTargetingTypes.h>'],
        'WebCore::TargetedFrameContent': ['<WebCore/ElementTargetingTypes.h>'],
        'WebCore::TargetedTextSearchResult': ['<WebCore/ElementTargetingTypes.h>'],
        'WebCore::TextAnimationData': ['<WebCore/TextAnimationTypes.h>'],
        'WebCore::TextAnimationRunMode': ['<WebCore/TextAnimationTypes.h>'],
        'WebCore::TextAnimationType': ['<WebCore/TextAnimationTypes.h>'],
        'WebCore::TextCheckingRequestData': ['<WebCore/TextChecking.h>'],
        'WebCore::TextCheckingResult': ['<WebCore/TextCheckerClient.h>'],
        'WebCore::TextCheckingType': ['<WebCore/TextChecking.h>'],
        'WebCore::TextDrawingModeFlags': ['<WebCore/GraphicsTypes.h>'],
        'WebCore::TextEffectData': ['<WebCore/TextAnimationTypes.h>'],
        'WebCore::TextExtraction::Item': ['<WebCore/TextExtractionTypes.h>'],
        'WebCore::TextExtraction::Result': ['<WebCore/TextExtractionTypes.h>'],
        'WebCore::TextIndicatorData': ['<WebCore/TextIndicator.h>'],
        'WebCore::TextIndicatorLifetime': ['<WebCore/TextIndicator.h>'],
        'WebCore::TextManipulationControllerManipulationResult': ['<WebCore/TextManipulationControllerManipulationFailure.h>'],
        'WebCore::TextManipulationTokenIdentifier': ['<WebCore/TextManipulationToken.h>'],
        'WebCore::ThirdPartyCookieBlockingMode': ['<WebCore/ThirdPartyCookieBlockingMode.h>'],
        'WebCore::TrackID': ['<WebCore/TrackBase.h>'],
        'WebCore::TrackInfo::TrackType': ['<WebCore/TrackInfo.h>'],
        'WebCore::TrackInfoTrackType': ['<WebCore/TrackInfo.h>'],
        'WebCore::UserGestureTokenIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::UserGestureTokenData': ['<WebCore/UserGestureIndicator.h>'],
        'WebCore::VideoInfo': ['<WebCore/TrackInfo.h>'],
        'WebCore::VideoRendererPreference': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::VideoRendererPreferences': ['<WebCore/MediaPlayerEnums.h>'],
        'WebCore::WindowIdentifier': ['<WebCore/GlobalWindowIdentifier.h>'],
        'WebCore::WritingTools::Context': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::ContextID': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::Action': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::TextSuggestion': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::Behavior': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::Session': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::Session::Type': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::Session::CompositionType': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::Session::ID': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::TextSuggestion::ID': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::WritingTools::TextSuggestionState': ['<WebCore/WritingToolsTypes.h>'],
        'WebCore::UsedLegacyTLS': ['<WebCore/ResourceResponseBase.h>'],
        'WebCore::UsedPortalTransform': ['<WebCore/PortalTransform.h>'],
        'WebCore::VideoFrameRotation': ['<WebCore/VideoFrame.h>'],
        'WebCore::GPUVideoEncoderFrameInfo': ['<WebCore/GPUVideoEncoder.h>'],
        'WebCore::VideoPlaybackQualityMetrics': ['<WebCore/VideoPlaybackQualityMetrics.h>'],
        'WebCore::VideoPresetData': ['<WebCore/VideoPreset.h>'],
        'WebCore::JSHandleIdentifier': ['<WebCore/WebKitJSHandle.h>'],
        'WebCore::WebLockIdentifierID': ['"GeneratedSerializers.h"'],
        'WebCore::WheelEventProcessingSteps': ['<WebCore/ScrollingCoordinatorTypes.h>'],
        'WebCore::WheelEventTestMonitorDeferReason': ['<WebCore/WheelEventTestMonitor.h>'],
        'WebCore::WheelScrollGestureState': ['<WebCore/PlatformWheelEvent.h>'],
        'WebCore::WillContinueLoading': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::WillInternallyHandleFailure': ['<WebCore/FrameLoaderTypes.h>'],
        'WebCore::WebTransportStreamIdentifier': ['"WebTransportSession.h"'],
        'WebCore::WebTransportSendGroupIdentifier': ['<WebCore/WebTransportSendGroup.h>'],
        'WebKit::ActivityStateChangeID': ['"DrawingAreaInfo.h"'],
        'WebKit::AllowOverwrite': ['"DownloadID.h"'],
        'WebKit::AppPrivacyReportTestingData': ['"AppPrivacyReport.h"'],
        'WebKit::AuthenticationChallengeIdentifier': ['"IdentifierTypes.h"'],
        'WebKit::BackForwardItemIdentifiers': ['"SessionState.h"'],
        'WebKit::BufferInSetType': ['"BufferIdentifierSet.h"'],
        'WebKit::BufferSetBackendHandle': ['"BufferAndBackendInfo.h"'],
        'WebKit::CallDownloadDidStart': ['"DownloadManager.h"'],
        'WebKit::CompletesDoubleClick': ['"GestureTypes.h"'],
        'WebKit::ConsumerSharedCARingBufferHandle': ['"SharedCARingBuffer.h"'],
        'WebKit::ContentWorldIdentifier': ['"ContentWorldShared.h"'],
        'WebKit::ContentWorldData': ['"ContentWorldData.h"'],
        'WebKit::ContentWorldOption': ['"ContentWorldShared.h"'],
        'WebKit::DidCacheOutgoingDocument': ['"SessionState.h"'],
        'WebKit::DocumentEditingContextRequest': ['"DocumentEditingContext.h"'],
        'WebKit::DragEventForwardingData': ['"DragEventForwardingData.h"'],
        'WebKit::DragOperationResult': ['"DragEventForwardingData.h"'],
        'WebKit::DrawingAreaIdentifier': ['"DrawingAreaInfo.h"'],
        'WebKit::FindDecorationStyle': ['"WebFindOptions.h"'],
        'WebKit::FindOptions': ['"WebFindOptions.h"'],
        'WebKit::FrameState': ['"SessionState.h"'],
        'WebKit::FrameTraversalResult': ['"GoToBackForwardItemParameters.h"'],
        'WebKit::GestureRecognizerState': ['"GestureTypes.h"'],
        'WebKit::GestureType': ['"GestureTypes.h"'],
        'WebKit::IPCTesterChoice': ['"IPCTesterPayload.h"'],
        'WebKit::IPCTesterColor': ['"IPCTesterPayload.h"'],
        'WebKit::IPCTesterFlag': ['"IPCTesterPayload.h"'],
        'WebKit::IPCTesterInner': ['"IPCTesterPayload.h"'],
        'WebKit::IPCTesterNode': ['"IPCTesterPayload.h"'],
        'WebKit::IPCTesterPayload': ['"IPCTesterPayload.h"'],
        'WebKit::IPCTesterVariant': ['"IPCTesterPayload.h"'],
        'WebKit::InputType': ['"FocusedElementInformation.h"'],
        'WebKit::JSObjectID': ['"JavaScriptEvaluationResult.h"'],
        'WebKit::SnapshotOption': ['"ImageOptions.h"'],
        'WebKit::LastNavigationWasAppInitiated': ['"AppPrivacyReport.h"'],
        'WebKit::LayerHostingContextID': ['"LayerHostingContext.h"'],
        'WebKit::MessageBatchIdentifier': ['"NetworkConnectionToWebProcess.h"'],
        'WebKit::NavigationResponseForProcessSwap': ['"NavigationResponseProcessSwap.h"'],
        'WebKit::NavigationResponseWithoutProcessSwap': ['"NavigationResponseProcessSwap.h"'],
        'WebKit::NetworkActivityTracker::CompletionCode': ['"NetworkActivityTracker.h"'],
        'WebKit::PageGroupIdentifier': ['"IdentifierTypes.h"'],
        'WebKit::PDFAccessibilityDisplayModeState': ['"PDFAccessibilityDisplayModeState.h"'],
        'WebKit::PDFPluginDisplayMode': ['"PDFDisplayMode.h"'],
        'WebKit::PolicyListenerIdentifier': ['"PolicyListenerIdentifier.h"'],
        'WebKit::RealmIdentifier': ['"IdentifierTypes.h"'],
        'WebKit::PaymentSetupConfiguration': ['"PaymentSetupConfigurationWebKit.h"'],
        'WebKit::PaymentSetupFeatures': ['"ApplePayPaymentSetupFeaturesWebKit.h"'],
        'WebKit::PrepareSelectionForContextMenuResult': ['"RevealItem.h"'],
        'WebKit::ImageBufferSetPrepareBufferForDisplayInputData': ['"PrepareBackingStoreBuffersData.h"'],
        'WebKit::ImageBufferSetPrepareBufferForDisplayOutputData': ['"PrepareBackingStoreBuffersData.h"'],
        'WebKit::WebRTCNetwork::EcnMarking': ['"RTCNetwork.h"'],
        'WebKit::WebRTCNetwork::IPAddress': ['"RTCNetwork.h"'],
        'WebKit::WebRTCNetwork::SocketAddress': ['"RTCNetwork.h"'],
        'WebKit::ReloadFromOrigin': ['"WebExtensionTab.h"'],
        'WebKit::RemoteLayerBackingStoreProperties': ['"RemoteLayerBackingStore.h"'],
        'WebKit::RemoteVideoFrameReadReference': ['"RemoteVideoFrameIdentifier.h"'],
        'WebKit::RemoteVideoFrameReference': ['"RemoteVideoFrameIdentifier.h"'],
        'WebKit::RemoteVideoFrameWriteReference': ['"RemoteVideoFrameIdentifier.h"'],
        'WebKit::RemoteNativeImageReference': ['"RemoteNativeImageIdentifier.h"'],
        'WebKit::RemoteNativeImageReadReference': ['"RemoteNativeImageIdentifier.h"'],
        'WebKit::RemoteGPUIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::RemoteNativeImageWriteReference': ['"RemoteNativeImageIdentifier.h"'],
        'WebKit::RespectSelectionAnchor': ['"GestureTypes.h"'],
        'WebKit::SandboxExtensionHandle': ['"SandboxExtension.h"'],
        'WebKit::ScriptTrackingPrivacyHost': ['"ScriptTrackingPrivacyFilter.h"'],
        'WebKit::ScriptTrackingPrivacyRules': ['"ScriptTrackingPrivacyFilter.h"'],
        'WebKit::SelectionExtentAnchor': ['"GestureTypes.h"'],
        'WebKit::SelectionFlags': ['"GestureTypes.h"'],
        'WebKit::SelectionTouch': ['"GestureTypes.h"'],
        'WebKit::SelectWithGestureResult': ['"GestureTypes.h"'],
        'WebKit::SwapBuffersDisplayRequirement': ['"PrepareBackingStoreBuffersData.h"'],
        'WebKit::TapIdentifier': ['"IdentifierTypes.h"'],
        'WebKit::TextCheckerRequestID': ['"IdentifierTypes.h"'],
        'WebKit::TextInteractionSource': ['"GestureTypes.h"'],
        'WebKit::WebEventType': ['"WebEvent.h"'],
        'WebKit::WebEventInputSource': ['"WebEvent.h"'],
        'WebKit::WebExtensionContextInstallReason': ['"WebExtensionContextParameters.h"'],
        'WebKit::WebExtensionContextWindowIsClosing': ['"WebExtensionContextParameters.h"'],
        'WebKit::WebExtensionCookieFilterParameters': ['"WebExtensionCookieParameters.h"'],
        'WebKit::WebExtensionError': ['"WebExtensionError.h"'],
        'WebKit::WebExtensionSidebarSide': ['"WebExtensionSidebarParameters.h"'],
        'WebKit::WebExtensionTabImageFormat': ['"WebExtensionTab.h"'],
        'WebKit::WebExtensionWindowTypeFilter': ['"WebExtensionWindow.h"'],
        'WebKit::WebModelIdentifier': ['"WebModelIdentifier.h"'],
        'WebKit::WebGPU::BindGroupDescriptor': ['"WebGPUBindGroupDescriptor.h"'],
        'WebKit::WebGPU::BindGroupEntry': ['"WebGPUBindGroupEntry.h"'],
        'WebKit::WebGPU::BindGroupLayoutDescriptor': ['"WebGPUBindGroupLayoutDescriptor.h"'],
        'WebKit::WebGPU::BindGroupLayoutEntry': ['"WebGPUBindGroupLayoutEntry.h"'],
        'WebKit::WebGPU::BlendComponent': ['"WebGPUBlendComponent.h"'],
        'WebKit::WebGPU::BlendState': ['"WebGPUBlendState.h"'],
        'WebKit::WebGPU::BufferBinding': ['"WebGPUBufferBinding.h"'],
        'WebKit::WebGPU::BufferBindingLayout': ['"WebGPUBufferBindingLayout.h"'],
        'WebKit::WebGPU::BufferDescriptor': ['"WebGPUBufferDescriptor.h"'],
        'WebKit::WebGPU::CanvasConfiguration': ['"WebGPUCanvasConfiguration.h"'],
        'WebKit::WebGPU::Color': ['"WebGPUColor.h"'],
        'WebKit::WebGPU::ColorTargetState': ['"WebGPUColorTargetState.h"'],
        'WebKit::WebGPU::CommandBufferDescriptor': ['"WebGPUCommandBufferDescriptor.h"'],
        'WebKit::WebGPU::CommandEncoderDescriptor': ['"WebGPUCommandEncoderDescriptor.h"'],
        'WebKit::WebGPU::CompilationMessage': ['"WebGPUCompilationMessage.h"'],
        'WebKit::WebGPU::ComputePassDescriptor': ['"WebGPUComputePassDescriptor.h"'],
        'WebKit::WebGPU::ComputePassTimestampWrites': ['"WebGPUComputePassTimestampWrites.h"'],
        'WebKit::WebGPU::ComputePipelineDescriptor': ['"WebGPUComputePipelineDescriptor.h"'],
        'WebKit::WebGPU::DepthStencilState': ['"WebGPUDepthStencilState.h"'],
        'WebKit::WebGPU::DeviceDescriptor': ['"WebGPUDeviceDescriptor.h"'],
        'WebKit::WebGPU::Extent3D': ['"WebGPUExtent3D.h"'],
        'WebKit::WebGPU::ExternalTextureBindingLayout': ['"WebGPUExternalTextureBindingLayout.h"'],
        'WebKit::WebGPU::ExternalTextureDescriptor': ['"WebGPUExternalTextureDescriptor.h"'],
        'WebKit::WebGPU::FragmentState': ['"WebGPUFragmentState.h"'],
        'WebKit::WebGPU::ImageCopyBuffer': ['"WebGPUImageCopyBuffer.h"'],
        'WebKit::WebGPU::ImageCopyExternalImage': ['"WebGPUImageCopyExternalImage.h"'],
        'WebKit::WebGPU::ImageCopyExternalImageVideoSource': ['"WebGPUImageCopyExternalImage.h"'],
        'WebKit::WebGPU::ImageCopyTexture': ['"WebGPUImageCopyTexture.h"'],
        'WebKit::WebGPU::ImageCopyTextureTagged': ['"WebGPUImageCopyTextureTagged.h"'],
        'WebKit::WebGPU::ImageDataLayout': ['"WebGPUImageDataLayout.h"'],
        'WebKit::WebGPU::MultisampleState': ['"WebGPUMultisampleState.h"'],
        'WebKit::WebGPU::ObjectDescriptorBase': ['"WebGPUObjectDescriptorBase.h"'],
        'WebKit::WebGPU::Origin2D': ['"WebGPUOrigin2D.h"'],
        'WebKit::WebGPU::Origin3D': ['"WebGPUOrigin3D.h"'],
        'WebKit::WebGPU::PipelineDescriptorBase': ['"WebGPUPipelineDescriptorBase.h"'],
        'WebKit::WebGPU::PipelineLayoutDescriptor': ['"WebGPUPipelineLayoutDescriptor.h"'],
        'WebKit::WebGPU::PresentationContextDescriptor': ['"WebGPUPresentationContextDescriptor.h"'],
        'WebKit::WebGPU::PrimitiveState': ['"WebGPUPrimitiveState.h"'],
        'WebKit::WebGPU::ProgrammableStage': ['"WebGPUProgrammableStage.h"'],
        'WebKit::WebGPU::QuerySetDescriptor': ['"WebGPUQuerySetDescriptor.h"'],
        'WebKit::WebGPU::RenderBundleDescriptor': ['"WebGPURenderBundleDescriptor.h"'],
        'WebKit::WebGPU::RenderBundleEncoderDescriptor': ['"WebGPURenderBundleEncoderDescriptor.h"'],
        'WebKit::WebGPU::RenderPassColorAttachment': ['"WebGPURenderPassColorAttachment.h"'],
        'WebKit::WebGPU::RenderPassDepthStencilAttachment': ['"WebGPURenderPassDepthStencilAttachment.h"'],
        'WebKit::WebGPU::RenderPassDescriptor': ['"WebGPURenderPassDescriptor.h"'],
        'WebKit::WebGPU::RenderPassLayout': ['"WebGPURenderPassLayout.h"'],
        'WebKit::WebGPU::RenderPassTimestampWrites': ['"WebGPURenderPassTimestampWrites.h"'],
        'WebKit::WebGPU::RenderPipelineDescriptor': ['"WebGPURenderPipelineDescriptor.h"'],
        'WebKit::WebGPU::RequestAdapterOptions': ['"WebGPURequestAdapterOptions.h"'],
        'WebKit::WebGPU::SamplerBindingLayout': ['"WebGPUSamplerBindingLayout.h"'],
        'WebKit::WebGPU::SamplerDescriptor': ['"WebGPUSamplerDescriptor.h"'],
        'WebKit::WebGPU::ShaderModuleDescriptor': ['"WebGPUShaderModuleDescriptor.h"'],
        'WebKit::WebGPU::StencilFaceState': ['"WebGPUStencilFaceState.h"'],
        'WebKit::WebGPU::StorageTextureBindingLayout': ['"WebGPUStorageTextureBindingLayout.h"'],
        'WebKit::WebGPU::SupportedLimits': ['"WebGPUSupportedLimits.h"'],
        'WebKit::WebGPU::TextureBindingLayout': ['"WebGPUTextureBindingLayout.h"'],
        'WebKit::WebGPU::TextureDescriptor': ['"WebGPUTextureDescriptor.h"'],
        'WebKit::WebGPU::TextureViewDescriptor': ['"WebGPUTextureViewDescriptor.h"'],
        'WebKit::WebGPU::VertexAttribute': ['"WebGPUVertexAttribute.h"'],
        'WebKit::WebGPU::VertexBufferLayout': ['"WebGPUVertexBufferLayout.h"'],
        'WebKit::WebGPU::VertexState': ['"WebGPUVertexState.h"'],
        'WebKit::WebGPU::XREye': ['"WebGPUXREye.h"'],
        'WebKit::WebGPUAdapterIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUBindGroupIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUBindGroupLayoutIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUBufferIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUCommandBufferIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUCommandEncoderIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUCompositorIntegrationIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUComputePassEncoderIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUComputePipelineIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUDeviceIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUExternalTextureIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUPipelineLayoutIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUPresentationContextIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUQuerySetIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUQueueIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPURenderBundleIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPURenderBundleEncoderIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPURenderPassEncoderIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPURenderPipelineIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUSamplerIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUShaderModuleIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUTextureIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUTextureViewIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUXRBindingIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUXRProjectionLayerIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUXRSubImageIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebGPUXRViewIdentifier': ['"WebGPUIdentifier.h"'],
        'WebKit::WebJSBufferData': ['"WebUserContentControllerDataTypes.h"'],
        'WebKit::WebMouseEventSyntheticClickType': ['"WebMouseEvent.h"'],
        'WebKit::WebPushD::PushMessageForTesting': ['"PushMessageForTesting.h"'],
        'WebKit::WebPushD::WebPushDaemonConnectionConfiguration': ['"WebPushDaemonConnectionConfiguration.h"'],
        'WebKit::WebScriptMessageHandlerData': ['"WebUserContentControllerDataTypes.h"'],
        'WebKit::WebTransportSessionIdentifier': ['"WebTransportSession.h"'],
        'WebKit::WebCoreUserScriptData': ['"WebUserContentControllerDataTypes.h"'],
        'WebKit::WebCoreUserStyleSheetData': ['"WebUserContentControllerDataTypes.h"'],
        'WebKit::WebUserScriptData': ['"WebUserContentControllerDataTypes.h"'],
        'WebKit::WebUserStyleSheetData': ['"WebUserContentControllerDataTypes.h"'],
        'WTF::UnixFileDescriptor': ['<wtf/unix/UnixFileDescriptor.h>'],
        'WTF::SystemMemoryPressureStatus': ['<wtf/MemoryPressureHandler.h>'],
    }

    headers = []
    for header_info in header_infos_and_types['header_infos']:
        headers += header_info['headers']

    for type in header_infos_and_types['types']:
        if type.startswith("const "):
            type = type[6:]
        if type in special_cases:
            headers += special_cases[type]
            continue

        # The C++ API of WebGPU, which cannot be forward declared piecemeal.
        if type.startswith('::WebGPU::'):
            headers.append('<WebCore/WebGPUCppAPI.h>')
            continue

        if not for_implementation_file and type not in types_that_cannot_be_forward_declared():
            continue

        # We assume that we must include a header for a type iff it has a scope
        # resolution operator (::).
        split = type.split('::')
        if len(split) < 2:
            continue

        if split[0] == 'WebKit' or split[0] == 'IPC':
            headers.append('"%s.h"' % split[1])
        else:
            headers.append('<%s/%s.h>' % tuple(split[0:2]))

    return headers


def collect_header_conditions_for_receiver(receiver, header_conditions):
    type_conditions = {}
    for parameter in receiver.iterparameters():
        if not parameter.type in type_conditions:
            type_conditions[parameter.type] = []

        if not parameter.condition in type_conditions[parameter.type]:
            type_conditions[parameter.type].append(parameter.condition)

    if receiver.receiver_enabled_by:
        header_conditions['"SharedPreferencesForWebProcess.h"'] = [None]

    for parameter in receiver.iterparameters():
        type = parameter.type
        conditions = type_conditions[type]

        argument_encoder_headers = argument_coder_headers_for_type(type)
        if argument_encoder_headers:
            for header in argument_encoder_headers:
                if header not in header_conditions:
                    header_conditions[header] = []
                header_conditions[header].extend(conditions)

        type_headers = headers_for_type(type, True)
        for header in type_headers:
            if header not in header_conditions:
                header_conditions[header] = []
            header_conditions[header].extend(conditions)

    for message in receiver.messages:
        if message.enabled_by:
            header_conditions['"SharedPreferencesForWebProcess.h"'] = [None]
        if message.reply_parameters is not None:
            for reply_parameter in message.reply_parameters:
                type = reply_parameter.type
                argument_encoder_headers = argument_coder_headers_for_type(type)
                if argument_encoder_headers:
                    for header in argument_encoder_headers:
                        if header not in header_conditions:
                            header_conditions[header] = []
                        header_conditions[header].append(message.condition)

                type_headers = headers_for_type(type)
                for header in type_headers:
                    if header not in header_conditions:
                        header_conditions[header] = []
                    header_conditions[header].append(message.condition)

    return header_conditions


def generate_header_includes_from_conditions(header_conditions):
    result = []
    # FIXME(https://bugs.webkit.org/show_bug.cgi?id=241854): NOLINT due to order not as WebKit expects.
    for header in sorted(header_conditions):
        if header_conditions[header] and not None in header_conditions[header]:
            result.append('#if %s\n' % ' || '.join(sorted(set(header_conditions[header]))))
            result += ['#include %s // NOLINT\n' % header]
            result.append('#endif\n')
        else:
            result += ['#include %s // NOLINT\n' % header]
    return result


PROCESS_NAME_PREDICATES = {
    "UI": "!isInAuxiliaryProcess()",
    "Networking": "isInNetworkProcess()",
    "GPU": "isInGPUProcess()",
    "WebContent": "isInWebProcess()",
    "Model": "isInModelProcess()",
}


def generate_dispatched_for_x(dispatched_x, spacing='    '):
    if not dispatched_x:
        return []
    predicates = [PROCESS_NAME_PREDICATES[name] for name in dispatched_x.split('|') if name in PROCESS_NAME_PREDICATES]
    if not predicates:
        return []
    return ['%sASSERT(%s);\n' % (spacing, ' || '.join(predicates))]


def process_name_enumerator(dispatched_x):
    if not dispatched_x or '|' in dispatched_x:
        return "Unknown"
    return dispatched_x


# Whether the generated dispatch asks the receiver for the web process's shared preferences.
def receiver_needs_shared_preferences(receiver):
    return bool(receiver.receiver_enabled_by) or any(message.enabled_by for message in receiver.messages)


# A Swift receiver dispatched on a work queue rather than on the main thread: a stream receiver, or a WorkQueue one. Its
# handlers are called synchronously on that queue, and its forwarder keeps its target alive.
def swift_receiver_runs_on_work_queue(receiver):
    return receiver.has_attribute(STREAM_ATTRIBUTE) or receiver.has_attribute(WORK_QUEUE_ATTRIBUTE)


def generate_target_and_enabled_by_statements(receiver, messages):
    enabled_by = receiver.receiver_enabled_by
    enabled_by_conjunction = receiver.receiver_enabled_by_conjunction
    needs_shared_preferences = bool(enabled_by) or any([message.enabled_by for message in messages])
    connection_argument = 'connection' if receiver.shared_preferences_needs_connection else ''

    def append_swift_statements(result):
        if receiver.has_attribute(WORK_QUEUE_ATTRIBUTE):
            result.append('    ASSERT(m_workQueue && m_workQueue->isCurrent());\n')
        # A WorkQueue receiver's forwarder keeps its target alive, so there is no target to fetch either.
        if swift_receiver_runs_on_work_queue(receiver):
            # A stream receiver's target is held weakly and checked by its Swift dispatch, which decodes the message
            # first, so a target gone in a benign teardown race leaves the stream buffer in step. Asking Swift for the
            # target here as well costs more than the dispatch itself. A gone target has no shared preferences, so a
            # receiver with EnabledBy marks the message invalid then. Asking Swift for the shared preferences costs
            # about as much, so they come from a C++ provider when the receiver's host has set one.
            # A WorkQueue receiver's forwarder keeps its own copy, which only its queue reads and writes once it is receiving.
            if needs_shared_preferences and receiver.has_attribute(WORK_QUEUE_ATTRIBUTE):
                result.append('    auto& sharedPreferences = m_sharedPreferences;\n')
            elif needs_shared_preferences:
                result.append('    auto sharedPreferences = m_sharedPreferencesProvider ? m_sharedPreferencesProvider() : m_handler->sharedPreferencesForWebProcess();\n')
            return
        result.append('    auto target = getMessageTarget();\n')
        # If target is a nullptr, this means the Swift message receiver has been destroyed.
        # This makes no sense, since that Swift message receiver owns this class, the C++
        # message forwarder, so we should also have been destroyed. If this happens,
        # something somewhere is keeping an unexpected reference alive.
        # In debug builds, crash. In release builds, attempt to survive by behaving as if
        # corrupted data was received from the sender.
        result.append('    if (!target) {\n')
        result.append('        FATAL("Something is keeping a reference to the message forwarder");\n')
        result.append('        decoder.markInvalid();\n')
        result.append('        return;\n')
        result.append('    }\n')
        if needs_shared_preferences:
            # The Swift target takes the connection as a pointer (IPC::Connection is a Swift-imported reference type).
            result.append('    auto sharedPreferences = target->sharedPreferencesForWebProcess(%s);\n' % ('&' + connection_argument if connection_argument else ''))

    def append_cpp_statements(result):
        result.append('    auto sharedPreferences = sharedPreferencesForWebProcess(%s);\n' % connection_argument)

    result = []
    if_swift_enabled(receiver, result, append_swift_statements, append_cpp_statements if needs_shared_preferences else None)
    if needs_shared_preferences:
        result.append('    UNUSED_VARIABLE(sharedPreferences);\n')
    if enabled_by:
        runtime_enablement = generate_enabled_by(receiver, enabled_by, enabled_by_conjunction)
        result += [
            '    if (!sharedPreferences || !%s) {\n' % ('(%s)' % runtime_enablement if len(enabled_by) > 1 else runtime_enablement),
            '        RELEASE_LOG_ERROR(IPC, "Message %s received by a disabled message receiver %s", IPC::description(decoder.messageName()).characters());\n' % ('%s', receiver.name),
            '        decoder.markInvalid();\n',
            '        return;\n',
            '    }\n',
        ]
    return result


def generate_message_handler(receiver):
    header_conditions = {
        '"%s"' % messages_header_filename(receiver): [None],
        '"HandleMessage.h"': [None],
        '"Decoder.h"': [None],
    }

    collect_header_conditions_for_receiver(receiver, header_conditions)
    if receiver.swift_receiver_state_lender:
        header_conditions[swift_state_lender_header(receiver)] = [None]

    result = []

    result.append(_license_header)
    result.append('\n')
    result.append('#include "config.h"\n')

    if receiver.condition:
        result.append('#if %s\n' % receiver.condition)

    if receiver.receiver_name:
        result.append('#include "%s.h"\n\n' % receiver.receiver_name)
    else:
        if_swift_enabled(receiver, result, lambda x: x.append('#include "%s.h" // NOLINT\n' % 'Shared/WebKit-Swift'), lambda x: x.append('#include "%s.h"\n\n' % receiver.name))
    if receiver.swift_state:
        # For the Swift class that dispatches the messages that go to the receiver's Swift state.
        result.append('#include "Shared/WebKit-Swift.h" // NOLINT\n')
    result += generate_header_includes_from_conditions(header_conditions)
    result.append('\n')

    result.append('#if ENABLE(IPC_TESTING_API)\n')
    result.append('#include "JSIPCBinding.h"\n')
    result.append("#endif\n\n")

    result.append('namespace %s {\n\n' % receiver.namespace)

    if receiver.swift_state:
        dispatch_class = swift_state_dispatch_class(receiver)
        result.append('// The Swift dispatch of the messages that go to the receiver\'s Swift state, which keeps the state. It is made for the\n')
        result.append('// first of them, on the queue they are dispatched on, and kept until the receiver goes.\n')
        result.append('static %s& %s(IPC::SwiftStateDispatch& dispatch, %s& receiver)\n' % (dispatch_class, swift_state_dispatch_function(receiver), receiver.name))
        result.append('{\n')
        result.append('    if (!dispatch) [[unlikely]]\n')
        result.append('        dispatch.set(%s::create(&receiver));\n' % dispatch_class)
        result.append('    return dispatch.get<%s>();\n' % dispatch_class)
        result.append('}\n\n')

    async_messages = []
    sync_messages = []
    for message in receiver.messages:
        if message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
            sync_messages.append(message)
        else:
            async_messages.append(message)

    def collect_message_statements(messages, message_statement_function):
        result = []
        for condition, messages in itertools.groupby(messages, lambda m: m.condition):
            if condition:
                result.append('#if %s\n' % condition)
            for message in messages:
                if not message.is_async_reply:
                    result += message_statement_function(receiver, message)
            if condition:
                result.append('#endif\n')
        return result

    async_message_statements = collect_message_statements(async_messages, async_message_statement)
    sync_message_statements = collect_message_statements(sync_messages, sync_message_statement)

    def append_with_potentially_swiftified_classname(receiver, result, pattern):
        classname = receiver.name
        if_swift_enabled(receiver, result, lambda x: x.append(pattern % (classname + 'MessageForwarder')), lambda x: x.append(pattern % (classname)))

    if receiver.has_attribute(STREAM_ATTRIBUTE):
        append_with_potentially_swiftified_classname(receiver, result, 'void %s::didReceiveStreamMessage(IPC::StreamServerConnection& connection, IPC::Decoder& decoder)\n')
        result.append('{\n')
        assert not receiver.has_attribute(WANTS_DISPATCH_MESSAGE_ATTRIBUTE)
        assert not receiver.has_attribute(WANTS_ASYNC_DISPATCH_MESSAGE_ATTRIBUTE)
        result += generate_target_and_enabled_by_statements(receiver, receiver.messages)
        result += async_message_statements
        result += sync_message_statements
        if (receiver.superclass):
            result.append('    %s::didReceiveStreamMessage(connection, decoder);\n' % (receiver.superclass))
        else:
            result.append('    RELEASE_LOG_ERROR(IPC, "Unhandled stream message %s to %" PRIu64, IPC::description(decoder.messageName()).characters(), decoder.destinationID());\n')
            result.append('    decoder.markInvalid();\n')
        result.append('}\n')
    else:
        if receiver.receiver_name:
            result.append('void %s::didReceiveMessageWithReceiverName(IPC::Connection& connection, IPC::Decoder& decoder)\n' % receiver.receiver_name)
        elif receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE):
            append_with_potentially_swiftified_classname(receiver, result, 'void %s::didReceiveMessageWithReplyHandler(IPC::Decoder& decoder, Function<void(UniqueRef<IPC::Encoder>&&)>&& replyHandler)\n')
        else:
            append_with_potentially_swiftified_classname(receiver, result, 'void %s::didReceiveMessage(IPC::Connection& connection, IPC::Decoder& decoder)\n')
        result.append('{\n')
        result += generate_target_and_enabled_by_statements(receiver, async_messages)
        result += async_message_statements
        if receiver.has_attribute(WANTS_DISPATCH_MESSAGE_ATTRIBUTE) or receiver.has_attribute(WANTS_ASYNC_DISPATCH_MESSAGE_ATTRIBUTE):
            result.append('    if (dispatchMessage(connection, decoder))\n')
            result.append('        return;\n')
        if (receiver.superclass):
            result.append('    %s::didReceiveMessage(connection, decoder);\n' % (receiver.superclass))
        else:
            if not receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE):
                result.append('    UNUSED_PARAM(connection);\n')
            result.append('    RELEASE_LOG_ERROR(IPC, "Unhandled message %s to %" PRIu64, IPC::description(decoder.messageName()).characters(), decoder.destinationID());\n')
            result.append('    decoder.markInvalid();\n')
        result.append('}\n')

    if not receiver.has_attribute(STREAM_ATTRIBUTE) and (sync_messages or receiver.has_attribute(WANTS_DISPATCH_MESSAGE_ATTRIBUTE)):
        result.append('\n')
        append_with_potentially_swiftified_classname(receiver, result, 'void %s::didReceiveSyncMessage(IPC::Connection& connection, IPC::Decoder& decoder, UniqueRef<IPC::Encoder>& replyEncoder)\n')
        result.append('{\n')
        result += generate_dispatched_for_x(receiver.receiver_dispatched_to)
        result += generate_target_and_enabled_by_statements(receiver, sync_messages)
        result += sync_message_statements
        if receiver.has_attribute(WANTS_DISPATCH_MESSAGE_ATTRIBUTE):
            result.append('    if (dispatchSyncMessage(connection, decoder, replyEncoder))\n')
            result.append('        return;\n')
        if (receiver.superclass):
            result.append('    %s::didReceiveSyncMessage(connection, decoder, replyEncoder);\n' % (receiver.superclass))
        else:
            if not receiver.has_attribute(NOT_USING_IPC_CONNECTION_ATTRIBUTE):
                result.append('    UNUSED_PARAM(connection);\n')
            result.append('    UNUSED_PARAM(replyEncoder);\n')
            result.append('    RELEASE_LOG_ERROR(IPC, "Unhandled synchronous message %s to %" PRIu64, description(decoder.messageName()).characters(), decoder.destinationID());\n')
            result.append('    decoder.markInvalid();\n')
        result.append('}\n')

    def append_swift_message_forwarder_methods(result):
        class_name = receiver.name
        weak_ref_class = class_name + 'WeakRef'
        forwarder_class = receiver.name + 'MessageForwarder'

        result.append('\n')
        # Workaround for rdar://163107752
        result.append('static std::unique_ptr<%s> make%sWeakRefUniquePtr(%s* WTF_NONNULL handler)\n' % (weak_ref_class, class_name, weak_ref_class))
        result.append('{\n')
        result.append('    auto newRef = _impl::_impl_%s::makeRetained(handler);\n' % (weak_ref_class))
        result.append('    return WTF::makeUniqueWithoutFastMallocCheck<%s>(newRef);\n' % (weak_ref_class))
        result.append('}\n')
        result.append('\n')

        result.append('%s::%s(%s* WTF_NONNULL target)\n' % (forwarder_class, forwarder_class, weak_ref_class))
        result.append('    : m_handler(make%sWeakRefUniquePtr(target))\n' % (class_name))
        result.append('{\n')
        result.append('}\n')
        result.append('\n')

        if receiver.has_attribute(WORK_QUEUE_ATTRIBUTE):
            result.append('void %s::startReceivingMessages(IPC::Connection& connection, WorkQueue& workQueue, uint64_t destinationID)\n' % forwarder_class)
            result.append('{\n')
            result.append('    if (!m_workQueue)\n')
            result.append('        m_workQueue = &workQueue;\n')
            result.append('    RELEASE_ASSERT(m_workQueue.get() == &workQueue);\n')
            result.append('    connection.addWorkQueueMessageReceiver(Messages::%s::messageReceiverName(), workQueue, *this, destinationID);\n' % receiver.name)
            result.append('}\n')
            result.append('\n')
            if receiver_needs_shared_preferences(receiver):
                result.append('void %s::updateSharedPreferences(SharedPreferencesForWebProcess sharedPreferences)\n' % forwarder_class)
                result.append('{\n')
                result.append('    RefPtr workQueue = m_workQueue;\n')
                result.append('    if (!workQueue) {\n')
                result.append('        m_sharedPreferences = WTF::move(sharedPreferences);\n')
                result.append('        return;\n')
                result.append('    }\n')
                result.append('    workQueue->dispatch([protectedThis = Ref { *this }, sharedPreferences = WTF::move(sharedPreferences)] mutable {\n')
                result.append('        protectedThis->m_sharedPreferences = WTF::move(sharedPreferences);\n')
                result.append('    });\n')
                result.append('}\n')
                result.append('\n')

        if not swift_receiver_runs_on_work_queue(receiver):
            result.append('std::optional<%s> %s::getMessageTarget()\n' % (swift_receiver_target_class(receiver), forwarder_class))
            result.append('{\n')
            result.append('    if (!m_handler->hasMessageTarget())\n')
            result.append('        return std::nullopt;\n')
            result.append('    return m_handler->messageTarget();\n')
            result.append('}\n')
            result.append('\n')

        result.append('%s::~%s()\n' % (forwarder_class, forwarder_class))
        result.append('{\n')
        result.append('}\n')
        result.append('\n')
        if receiver.has_swift_receiver_owner():
            for hook in SWIFT_RECEIVER_OWNER_CLIENT_FUNCTIONS:
                result.append('void %s::%s()\n' % (forwarder_class, hook))
                result.append('{\n')
                result.append('    m_handler->%s();\n' % hook)
                result.append('}\n')
                result.append('\n')
        if receiver.swift_receiver_state_lender:
            result.append('void %s::setStateLender(%s& lender)\n' % (forwarder_class, receiver.swift_receiver_state_lender))
            result.append('{\n')
            result.append('    m_stateLender = &lender;\n')
            result.append('}\n')
            result.append('\n')
        if receiver.is_recordable():
            result += recorder_forwarder_methods(receiver)

    if_swift_enabled(receiver, result, append_swift_message_forwarder_methods, None)

    result.append('\n')
    result.append('} // namespace WebKit\n')

    if cxx_decoded_taker_types(receiver) or cxx_encoded_reply_messages(receiver):
        taker_condition = receiver.swift_implementation_build_enabled_by
        if taker_condition:
            result.append('\n#if ENABLE(%s)\n' % taker_condition)
        if cxx_decoded_taker_types(receiver):
            result.append('\nnamespace IPC {\n\n')
            for type, conditions in cxx_decoded_taker_types(receiver):
                definition = '%s takeDecoded(CxxDecodedArgument<%s>& argument)\n{\n    auto value = argument.take();\n    RELEASE_ASSERT(value);\n    return WTF::move(*value);\n}\n' % (type, type)
                result.append(surround_in_conditions(definition, conditions))
            result.append('\n} // namespace IPC\n')
        if cxx_encoded_reply_messages(receiver):
            result.append('\nnamespace CxxEncodedReplies {\nnamespace %s {\n\n' % receiver.name)
            for message in cxx_encoded_reply_messages(receiver):
                result.append(surround_in_condition('void %s\n{\n    encoder.encodeWithArgumentCoder(%s);\n}\n' % (cxx_encoded_reply_function(message, True), cxx_encoded_reply_argument(message)), message.condition))
            result.append('\n} // namespace %s\n} // namespace CxxEncodedReplies\n' % receiver.name)
        if taker_condition:
            result.append('\n#endif // ENABLE(%s)\n' % taker_condition)

    def append_complete_with_default_reply_definitions(result):
        reply_messages = messages_with_completion_handlers(receiver)
        if not reply_messages:
            return
        result.append('\n')
        result.append('namespace CompletionHandlers {\nnamespace %s {\n\n' % receiver.name)
        result.append('\n\n'.join([render_for_reply_types(receiver, x, lambda m: message_to_complete_with_default_reply_definition(receiver, m) + '\n\n' + message_to_drop_without_reply_definition(receiver, m)) for x in messages_with_distinct_reply_types(receiver)]))
        for message in messages_with_distinct_primitive_reply_types(receiver):
            result.append('\n\n%s' % render_for_reply_types(receiver, message, lambda m: message_to_complete_definition(receiver, m)))
        result.append('\n\n')
        result.append('} // namespace %s\n} // namespace CompletionHandlers\n' % receiver.name)
    if_swift_enabled(receiver, result, append_complete_with_default_reply_definitions, None)

    result.append('\n')
    result.append('#if ENABLE(IPC_TESTING_API)\n')
    result.append('\n')
    result.append('namespace IPC {\n')
    result.append('\n')
    for condition, messages in itertools.groupby(receiver.messages, lambda m: m.condition):
        if condition:
            result.append('#if %s\n' % condition)
        for message in messages:
            result.append('template<> std::optional<JSC::JSValue> jsValueForDecodedMessage<MessageName::%s_%s>(JSC::JSGlobalObject* globalObject, Decoder& decoder)\n' % (receiver.name, message.name))
            result.append('{\n')
            result.append('    return jsValueForDecodedArguments<Messages::%s::%s::%s>(globalObject, decoder);\n' % (receiver.name, message.name, 'Arguments'))
            result.append('}\n')
            has_reply = message.reply_parameters is not None
            if has_reply:
                result.append('template<> std::optional<JSC::JSValue> jsValueForDecodedMessageReply<MessageName::%s_%s>(JSC::JSGlobalObject* globalObject, Decoder& decoder)\n' % (receiver.name, message.name))
                result.append('{\n')
                result.append('    return jsValueForDecodedArguments<Messages::%s::%s::%s>(globalObject, decoder);\n' % (receiver.name, message.name, 'ReplyArguments'))
                result.append('}\n')
        if condition:
            result.append('#endif\n')
    result.append('\n')
    result.append('}\n')
    result.append('\n')
    result.append('#endif\n')
    result.append('\n')

    if receiver.condition:
        result.append('\n')
        result.append('#endif // %s\n' % receiver.condition)

    return ''.join(result)


def block_to_line_comments(block_comment):
    lines = block_comment.strip().split('\n')
    result = []

    for line in lines:
        line = line.strip()
        if line.startswith('/*'):
            line = line[2:].lstrip()
        if line.endswith('*/'):
            line = line[:-2].rstrip()
        if line.startswith('*'):
            line = line[1:].lstrip()
        if line:
            result.append(f"// {line}")
        else:
            result.append("//")
    return '\n'.join(result)


def swift_receiver_condition(receiver):
    try:
        return swift_types.swift_condition(receiver.condition)
    except swift_types.UnmappableSwiftCondition as error:
        raise Exception('ERROR: Receiver %s is under a condition Swift cannot evaluate: %s' % (receiver.name, error))


# Generated Swift dispatches a message that takes Swift types on the main actor, through MainActor.assumeIsolated,
# except on a stream or WorkQueue receiver, which is dispatched on its work queue. A message whose reply is AnyThread
# or MainThreadCallback belongs to a receiver dispatched on a work queue, so it can't take Swift types otherwise.
def check_swift_types_are_dispatched_on_main_thread(receiver):
    if swift_receiver_runs_on_work_queue(receiver):
        return
    for message in receiver.messages:
        if not receiver.takes_swift_types(message):
            continue
        for attribute in (ANYTHREADCALLBACK_ATTRIBUTE, MAINTHREADCALLBACK_ATTRIBUTE):
            if message.has_attribute(attribute):
                raise Exception('ERROR: Message %s.%s takes Swift types, which are dispatched on the main thread, but is %s, '
                                'which is for a receiver dispatched on a work queue. Only a stream or WorkQueue receiver can '
                                'take Swift types off the main thread.' % (receiver.name, message.name, attribute))


# The Swift dispatch of a message to a stream receiver whose state C++ lends: the handler takes the state inout, and
# C++ calls this only while it lends it, on the stream connection's work queue. Rather than marking the message invalid
# itself, which would need the connection, this tells C++ what became of it. A SwiftMayDecline handler returns false to
# decline the message, which the lender then handles. The handler is called during the dispatch, so it borrows its arguments:
# the C++ that calls this would otherwise copy each one that isn't trivially copyable, for every message.
# The Swift decoding of the arguments of a message that takes Swift types, by a dispatch that returns its Invalid result if
# they are malformed.
# With decode_context, the dispatch first asks the target, with the state, for the context to decode the arguments whose coders
# take one ('SwiftDecodeContext='), and tells those coders if the message is malformed (decodeFailed(context:)).
def swift_types_argument_decoding(message, indent, decode_context=None):
    result = []
    if not message.parameters:
        return result
    for parameter in message.parameters:
        result.append('%slet %s: %s\n' % (indent, parameter.name, swift_types.swift_type_and_coder(parameter.type)[0]))
    # A coder that took the context is told when the message turns out to be malformed, so that it can undo what its decode
    # did with the context.
    decode_context_coders = []
    if decode_context:
        result.append('%slet decodeContext = target.%s(state: state)\n' % (indent, decode_context))
        for parameter in message.parameters:
            coder = swift_types.swift_coder(parameter.type)
            if swift_types.takes_decode_context(parameter.type) and coder not in decode_context_coders:
                decode_context_coders.append(coder)
    # Swift can't destroy a ~Copyable value on some paths out of a block and not others, so each argument of a message with
    # an owned argument is decoded in a block of its own.
    decodes_each_in_own_block = any(swift_types.is_owned_type(parameter.type) for parameter in message.parameters)
    for index, parameter in enumerate(message.parameters):
        if index == 0 or decodes_each_in_own_block:
            result.append('%sdo {\n' % indent)
        context = ', context: decodeContext' if decode_context and swift_types.takes_decode_context(parameter.type) else ''
        result.append('%s    %s = try %s.decode(from: &decoder%s)\n' % (indent, parameter.name, swift_types.swift_coder(parameter.type), context))
        if index == len(message.parameters) - 1 or decodes_each_in_own_block:
            result.append('%s} catch {\n' % indent)
            for coder in decode_context_coders:
                result.append('%s    %s.decodeFailed(context: decodeContext)\n' % (indent, coder))
            result.append('%s    return .Invalid\n' % indent)
            result.append('%s}\n' % indent)
    return result


def swift_lent_state_dispatch_function(receiver, message):
    may_decline = message.has_attribute(SWIFT_MAY_DECLINE_ATTRIBUTE)
    takes_swift_types = receiver.takes_swift_types(message)
    parameters = ['state: inout %s.State' % receiver.name]
    arguments = ['state: &state']
    for parameter in message.parameters:
        if not takes_swift_types:
            parameters.append('%s: %s%s' % (parameter.name, swift_borrowing_prefix(parameter.type), swift_type_name(parameter.type)))
        arguments.append('%s: %s' % (parameter.name, parameter.name))
    if takes_swift_types:
        parameters.append('decoder: inout IPC.SwiftDecoder')
    result = []
    result.append('\n')
    result.append('    @used\n')
    result.append('    func dispatch%s(\n' % message.name)
    result.append(',\n'.join(['        %s' % parameter for parameter in parameters]))
    result.append('\n    ) -> IPC.SwiftLentStateDispatch {\n')
    if takes_swift_types:
        result += swift_types_argument_decoding(message, '        ', message.swift_decode_context())
    result.append('        do throws(InvalidMessage) {\n')
    result.append('            %stry mayThrowInvalidMessage(\n' % ('let handled = ' if may_decline else ''))
    result.append('                target.%s(\n' % handler_function_name(message))
    result.append(',\n'.join(['                    %s' % argument for argument in arguments]))
    result.append('\n                )\n')
    result.append('            )\n')
    if may_decline:
        result.append('            return handled ? .Handled : .Declined\n')
    result.append('        } catch {\n')
    result.append('            return .Invalid\n')
    result.append('        }\n')
    if not may_decline:
        result.append('        return .Handled\n')
    result.append('    }\n')
    return result


# For a receiver with 'SwiftImplementation', a C++ class, the generated Swift implements, with @cxx @implementation, the
# dispatch function the messages header declares for each message that takes Swift types. It is a Swift receiver's
# dispatch with the receiver as its first argument, the target, and the decoder it lends by value.
def generate_swift_message_handler(receiver):
    implementation = receiver.is_swift_implementation()
    assert (receiver.swift_receiver or receiver.swift_receiver_build_enabled_by or implementation)
    check_swift_types_are_dispatched_on_main_thread(receiver)
    result = []
    result.append(block_to_line_comments(_license_header))
    result.append('\n')
    result.append('\n')
    if receiver.condition:
        result.append('#if %s\n' % swift_receiver_condition(receiver))
    if swift_build_enabled_by(receiver):
        result.append('#if ENABLE_%s\n' % (swift_build_enabled_by(receiver)))
    result.append('import WebKit_Internal\n')
    # Some WebCore type aliases are declared in several headers; import their defining module explicitly.
    result.append('import WebCore_Private\n')
    result.append('#if hasFeature(Embedded)\n')
    result.append('import _Concurrency\n')
    result.append('internal import WebCore\n')
    result.append('#endif\n')
    if receiver.condition:
        result.append('#endif\n')
    if swift_build_enabled_by(receiver):
        result.append('#endif\n')
    result.append('\n')

    class_name = swift_implementation_receiver_class(receiver).replace('::', '.') if implementation else receiver.name
    message_forwarder_class = class_name + 'MessageForwarder'
    ref_message_forwarder_class = 'Ref' + message_forwarder_class
    weak_ref_class = class_name + 'WeakRef'
    if not implementation and receiver.swift_target:
        class_name = receiver.swift_target

    if receiver.condition:
        result.append('#if %s\n' % swift_receiver_condition(receiver))
    if swift_build_enabled_by(receiver):
        result.append('#if ENABLE_%s\n' % (swift_build_enabled_by(receiver)))

    # A receiver with 'SwiftState=' whose messages all go to its Swift state has no @cxx @implementation dispatch.
    emits_extension = implementation and bool(swift_implementation_messages(receiver) or not receiver.swift_state)
    if emits_extension:
        result.append('extension SwiftDispatch.%s {\n' % receiver.name)
    first_message_index = len(result)
    if not implementation and not swift_receiver_runs_on_work_queue(receiver):
        result.append('// Safety: target is only written in init, assumeIsolated asserts the main thread, and weak loads are atomic in the Swift runtime\n')
    if not implementation:
        result.append('@_expose(Cxx)\n')
    if not implementation:
        if swift_receiver_runs_on_work_queue(receiver):
            # A stream receiver's forwarder keeps its target alive, as the stream connection keeps a C++ receiver alive
            # while it is registered and while it dispatches a batch of messages to it. A weak reference, loaded for
            # each message, costs more than anything else in dispatch, and makes the target's reference counting go
            # through a side table. The target must not keep its forwarder. A WorkQueue receiver's does the same, as
            # the connection keeps a C++ WorkQueue receiver alive while it is registered and for each message it dispatches.
            result.append('final class %s {\n' % (weak_ref_class))
            result.append('    private let target: %s\n' % (class_name))
        else:
            result.append('final class %s: @unchecked Sendable {\n' % (weak_ref_class))
            result.append('    private weak var target: %s?\n' % (class_name))
        if receiver.has_attribute(SWIFT_ACTOR_ATTRIBUTE) or receiver.swift_target:
            # Only Swift makes it, and the C++ header can't take an actor, or a target that a C++ class's name hides.
            result.append('    @_expose(!Cxx)\n')
        # Only this file makes one (create(target:), withMainActorTarget(_:)): a main-thread box hands out its target
        # without a check, so a box made elsewhere could carry the target to another thread.
        result.append('    fileprivate init(target: %s) {\n' % (class_name))
        result.append('        self.target = target\n')
        result.append('    }\n')
        # @used ensures these are retained even with -O -wmo: rdar://179098545
        if receiver.has_swift_receiver_owner():
            for hook in SWIFT_RECEIVER_OWNER_CLIENT_FUNCTIONS:
                result.append('\n')
                result.append('    @used\n')
                result.append('    func %s() {\n' % hook)
                result.append('        target.%s()\n' % hook)
                result.append('    }\n')
        if swift_receiver_runs_on_work_queue(receiver):
            if receiver_needs_shared_preferences(receiver) and receiver.has_attribute(STREAM_ATTRIBUTE):
                result.append('\n')
                result.append('    @used\n')
                result.append('    func sharedPreferencesForWebProcess() -> WebKit.OptionalSharedPreferencesForWebProcess {\n')
                result.append('        target.sharedPreferencesForWebProcess()\n')
                result.append('    }\n')
        else:
            # Two calls rather than one returning an Optional, which C++ handles through Swift's generic
            # value witnesses. Both are on the main thread, so the target can't go away between them.
            result.append('\n')
            result.append('    @used\n')
            result.append('    func hasMessageTarget() -> Bool {\n')
            result.append('        target != nil\n')
            result.append('    }\n')
            result.append('\n')
            result.append('    @used\n')
            result.append('    func messageTarget() -> %s {\n' % (class_name))
            result.append('        guard let target else {\n')
            result.append('            fatalError("messageTarget() called without a message target")\n')
            result.append('        }\n')
            result.append('        return target\n')
            result.append('    }\n')

    reply_values = []
    completion_handler_replies = []

    # A Swift handler cannot throw across the C++ boundary - swiftc will not represent a throwing
    # function in C++ at all - so IPC dispatch is pointed at one of these instead. Each catches a
    # failed message check on the handler's behalf, and supplies the reply if the message has one.
    # A receiver with 'SwiftState=' dispatches the messages that go to its Swift state from a Swift class, which generated
    # Swift declares after the receiver's @cxx @implementation dispatch functions, in state_result.
    cxx_class_name = class_name
    main_result = result
    state_result = []
    for message in receiver.messages:
        dispatches_to_swift_state = receiver.dispatches_to_swift_state(message)
        if not (receiver.takes_swift_types(message) if receiver.is_swift_implementation() else generates_swift_trampoline(receiver, message)):
            continue
        implementation = receiver.is_swift_implementation() and not dispatches_to_swift_state
        class_name = receiver.swift_state if dispatches_to_swift_state else cxx_class_name
        result = state_result if dispatches_to_swift_state else main_result

        message_start = len(result)
        if receiver.swift_receiver_state_lender:
            result += swift_lent_state_dispatch_function(receiver, message)
            if message.condition:
                try:
                    condition = swift_types.swift_condition(message.condition)
                except swift_types.UnmappableSwiftCondition as error:
                    raise Exception('ERROR: Message %s.%s is under a condition Swift cannot evaluate: %s' % (receiver.name, message.name, error))
                result.insert(message_start, '\n    #if %s' % condition)
                result.append('    #endif\n')
            continue

        connection_type = 'IPC.StreamServerConnection' if receiver.has_attribute(STREAM_ATTRIBUTE) else 'IPC.Connection'
        # A message that takes Swift types is decoded here, from a decoder C++ lends for the duration of
        # this call, and its reply is encoded by the Invocation. Returning false tells C++ that the
        # arguments were malformed.
        takes_swift_types = receiver.takes_swift_types(message)
        has_reply = message.reply_parameters is not None
        # `sending` rather than marking these types Sendable: C++ hands each value to dispatch and
        # does not use it again, which is a far narrower claim than the type being safe to share.
        # A stream message that takes Swift types passes its connection to dispatch and its handler only if it is
        # WantsConnection: Swift retains a connection argument that it uses after calling C++, as dispatch does to
        # decode. Without one, dispatch marks a message its handler finds invalid through its decoder.
        decodes_on_stream = takes_swift_types and receiver.has_attribute(STREAM_ATTRIBUTE)
        passes_connection = not decodes_on_stream or message.has_attribute(WANTS_CONNECTION_ATTRIBUTE)
        invalid_message_target = '&decoder' if decodes_on_stream else 'connection'
        # An actor receiver's dispatch sends the connection into the actor, as main-thread dispatch sends it to the main actor.
        sends_connection = not swift_receiver_runs_on_work_queue(receiver) or receiver.has_attribute(SWIFT_ACTOR_ATTRIBUTE)
        parameters = ['connection: %s%s' % ('sending ' if sends_connection else '', connection_type)] if passes_connection else []
        arguments = ['connection: connection'] if passes_connection else []
        if takes_swift_types and receiver.has_attribute(SWIFT_DESTINATION_ID_ATTRIBUTE):
            arguments.append('destinationID: destinationID')
        decoded_parameters = []
        owned_parameter_names = [parameter.name for parameter in message.parameters if takes_swift_types and not parameter.attributes and swift_types.is_owned_type(parameter.type)]
        # Arguments whose bytes are lent to the handler: generated Swift decodes past them, and lends them once the
        # arguments after them are decoded, for the handler call, which must be during dispatch.
        lent_parameters = []
        for parameter in message.parameters:
            if takes_swift_types and parameter.has_attribute(CXX_DECODED_ATTRIBUTE):
                decoded_parameters.append((parameter.name, 'CxxDecodedArguments.%s.%s' % (receiver.name, cxx_decoded_argument_name(message, parameter)), None))
            elif takes_swift_types and parameter.has_attribute(LENT_ATTRIBUTE):
                # The model checked that the handler is called during dispatch.
                lent_parameters.append(parameter.name)
                decoded_parameters.append((parameter.name, swift_types.LENT_BYTES_SWIFT_TYPE, LENT_BYTES_CODER))
            elif takes_swift_types:
                decoded_parameters.append((parameter.name,) + swift_types.swift_type_and_coder(parameter.type))
            elif parameter.has_attribute(LENT_ATTRIBUTE):
                # The model checked that the handler is called during dispatch, while the argument's message lasts.
                parameters.append('%s: borrowing %s' % (parameter.name, swift_type_name(parameter.type)))
            else:
                parameters.append('%s: sending %s' % (parameter.name, swift_type_name(parameter.type)))
            arguments.append('%s: %s' % (parameter.name, parameter.name))
        if takes_swift_types:
            parameters.append('decoder: inout IPC.SwiftDecoder')
            if has_reply:
                parameters.append('replyEncoder: sending IPC.SwiftReplyEncoder')
        elif has_reply:
            parameters.append('completionHandler: sending CompletionHandlers.%s.%sCompletionHandler' % (receiver.name, message.name))

        # A handler may be async, unless the message is SwiftSyncHandler, and even a Synchronous reply
        # may be sent after dispatch returns, since handleMessageSynchronous moves the reply encoder into
        # the completion handler. Handlers are isolated to the main actor, so dispatch enters it with
        # assumeIsolated, which also asserts that IPC really did dispatch us on the main thread, and
        # runs the handler in a Task which starts inline, so it stays in order with C++-handled
        # messages, and which inherits that isolation, so it stays on the main thread. The work
        # lives in an async method rather than the Task's closure: a typed `catch` inside the closure
        # widens to `any Error`, and spelling the type makes the closure throwing, which
        # -Werror NoUseUnstructuredThrowingTask rejects.
        # A SwiftSyncHandler handler is called directly instead, with no Task or Invocation. Calling an
        # async handler there does not compile.
        # A stream receiver's handler is always called directly, on the stream connection's work queue
        # rather than the main actor. The receiver is confined to that queue, so dispatch asserts it is
        # there instead of entering an actor. A WorkQueue receiver's handler is called directly too, on
        # the queue its forwarder is registered with, which only that registration determines, or, with
        # 'SwiftActor', inside its actor, whose executor must be that queue.
        # A SwiftCompletionHandler handler is given the message's generated reply object, which holds the completion
        # handler and sends the reply when the handler calls it, and dispatch sends no reply of its own.
        is_stream = receiver.has_attribute(STREAM_ATTRIBUTE)
        runs_on_work_queue = swift_receiver_runs_on_work_queue(receiver)
        gives_completion_handler = message.has_attribute(SWIFT_COMPLETION_HANDLER_ATTRIBUTE)
        sync_handler = message.has_attribute(SWIFT_SYNC_HANDLER_ATTRIBUTE) or runs_on_work_queue
        # FIXME(rdar://189495426): store arguments in an Invocation class to work around Windows tail
        # call problem.
        invocation_class = '%sInvocation' % message.name
        if takes_swift_types:
            stored = ['target: %s' % class_name, 'connection: %s' % connection_type]
            stored += ['%s: %s' % (name, swift_type) for name, swift_type, _ in decoded_parameters]
            if has_reply:
                stored.append('replyEncoder: IPC.SwiftReplyEncoder')
        else:
            stored = ['target: %s' % class_name] + [p.replace(': sending ', ': ') for p in parameters]
        stored_names = [p.split(':')[0] for p in stored]
        # The Invocation of a SwiftCompletionHandler message keeps the reply object rather than the completion handler,
        # which dispatch hands to the reply object as it makes the Invocation, on the main actor.
        stored_values = dict((name, name) for name in stored_names)
        completion_handler_reply_class = None
        if gives_completion_handler:
            completion_handler_reply_class = '%s%sReply' % (receiver.name, message.name)
            stored = [('completionHandler: %s' % completion_handler_reply_class) if p.startswith('completionHandler: ') else p for p in stored]
            stored_values['completionHandler'] = '%s(completionHandler)' % completion_handler_reply_class
            completion_handler_replies.append((message, completion_handler_reply_class))

        result.append('\n')
        if implementation:
            result.append('    @cxx\n')
            result.append('    @implementation\n')
            result.append('    static func dispatch%s(\n' % message.name)
            # Main-thread dispatch sends the target to the main actor, as it does the connection.
            implementation_parameters = ['_ target: %s%s' % ('' if runs_on_work_queue else 'sending ', class_name)] + ['_ %s' % parameter.replace(': inout IPC.SwiftDecoder', ': IPC.SwiftDecoder') for parameter in parameters]
            result.append(',\n'.join(['        %s' % parameter for parameter in implementation_parameters]))
            result.append('\n    ) -> Bool {\n')
            if decoded_parameters or decodes_on_stream:
                result.append('        var decoder = decoder\n')
        else:
            result.append('    @used\n')
            result.append('    func dispatch%s(\n' % message.name)
            result.append(',\n'.join(['        %s' % parameter for parameter in parameters]))
            result.append('\n    ) -> Bool {\n' if takes_swift_types else '\n    ) {\n')
        if is_stream and not decodes_on_stream:
            result.append('        assert(connection.isCurrentWorkQueue())\n')
        if decoded_parameters:
            for name, swift_type, coder in decoded_parameters:
                if coder == LENT_BYTES_CODER:
                    result.append('        var %sPosition = IPC.LentBytesPosition()\n' % name)
                    continue
                result.append('        let %s: %s\n' % (name, swift_type))
            # Lent bytes and C++-decoded arguments decode without throwing, so a message with no Swift-decoded
            # argument has no do block, whose catch would be unreachable.
            needs_do = any(coder and coder != LENT_BYTES_CODER for _, _, coder in decoded_parameters)
            # Swift can't destroy a ~Copyable value on some paths out of a block and not others, so each argument of a
            # message with an owned argument is decoded in a block of its own, out of which every path either returns
            # or leaves it decoded.
            decodes_each_in_own_block = any(name in owned_parameter_names for name, _, _ in decoded_parameters)
            indent = '            ' if needs_do and not decodes_each_in_own_block else '        '
            if needs_do and not decodes_each_in_own_block:
                result.append('        do {\n')
            for name, swift_type, coder in decoded_parameters:
                if decodes_each_in_own_block and coder and coder != LENT_BYTES_CODER:
                    result.append('        do {\n')
                    result.append('            %s = try %s.decode(from: &decoder)\n' % (name, coder))
                    result.append('        } catch {\n')
                    result.append('            return false\n')
                    result.append('        }\n')
                    continue
                if coder == LENT_BYTES_CODER:
                    result.append('%sguard decoder.decodeLentBytesPosition(&%sPosition) else {\n' % (indent, name))
                    result.append('%s    return false\n' % indent)
                    result.append('%s}\n' % indent)
                    continue
                if coder:
                    result.append('%s%s = try %s.decode(from: &decoder)\n' % (indent, name, coder))
                    continue
                # A C++-decoded argument: its holder, or nil if it is malformed.
                decoded_name = 'decoded%s%s' % (name[0].upper(), name[1:])
                guard_line = '%sguard let %s = %s.decode(&decoder) else {' % (indent, decoded_name, swift_type)
                if len(guard_line) > 140:
                    # As swift-format breaks a guard that does not fit its line length: `else` on a line of its own,
                    # then the condition on a line of its own, then the call's argument on a line of its own.
                    binding = 'let %s = %s.decode(' % (decoded_name, swift_type)
                    if len('%sguard %s&decoder)' % (indent, binding)) <= 140:
                        guard_line = '%sguard %s&decoder)\n%selse {' % (indent, binding, indent)
                    elif len('%s    %s&decoder)' % (indent, binding)) <= 140:
                        guard_line = '%sguard\n%s    %s&decoder)\n%selse {' % (indent, indent, binding, indent)
                    else:
                        guard_line = '%sguard\n%s    %s\n%s        &decoder\n%s    )\n%selse {' % (indent, indent, binding, indent, indent, indent)
                result.append(guard_line + '\n')
                result.append('%s    return false\n' % indent)
                result.append('%s}\n' % indent)
                result.append('%s%s = %s\n' % (indent, name, decoded_name))
            if needs_do and not decodes_each_in_own_block:
                result.append('        } catch {\n')
                result.append('            return false\n')
                result.append('        }\n')
        if takes_swift_types and receiver.has_attribute(SWIFT_DESTINATION_ID_ATTRIBUTE):
            # Read before the handler call, which may be in a closure that the decoder can't be sent into.
            result.append('        let destinationID = decoder.destinationID()\n')
        reply_statements = []
        cancel_statements = []
        reply_value_type = None
        if takes_swift_types and has_reply:
            encoding_statements = swift_reply_encoding_statements(message, 'reply', 'replyEncoder')
            reply_statements = encoding_statements + ['replyEncoder.send()']
            cancel_statements = ['replyEncoder.cancel()']
            if gives_swift_reply_value(message):
                # The handler is given the reply as a value, which it may send after dispatch returns.
                reply_value_type = '%s%sReply' % (receiver.name, message.name)
                arguments.append('reply: %s(replyEncoder: replyEncoder)' % reply_value_type)
                reply_statements = []
                cancel_statements = []
                reply_values.append((message, reply_value_type, encoding_statements, drops_unsent_swift_reply_value(receiver, message)))
            elif is_stream and message.has_attribute(SYNCHRONOUS_ATTRIBUTE) and not message.has_attribute(NOT_STREAM_ENCODABLE_REPLY_ATTRIBUTE):
                # A Synchronous reply that doesn't fit in the stream buffer is encoded a second time, out of stream.
                reply_statements = encoding_statements + ['if !replyEncoder.send() {'] + ['    %s' % statement for statement in encoding_statements] + ['    replyEncoder.send()', '}']
            elif runs_on_work_queue and not message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
                # A stream or WorkQueue receiver's handler is synchronous, so it is given its asynchronous reply as a
                # value to send when it has the reply, or drop to send the default reply.
                reply_value_type = '%s%sReply' % (receiver.name, message.name)
                arguments.append('reply: %s(replyEncoder: replyEncoder)' % reply_value_type)
                reply_statements = []
                cancel_statements = []
                reply_values.append((message, reply_value_type, encoding_statements, False))
        elif has_reply:
            reply_statements = [swift_reply_completion_call(receiver, message, 'reply')]
            cancel_statements = swift_failed_check_reply_statements(receiver, message)
            if gives_completion_handler:
                # The handler replies through the reply object; a failed check replies only if it has not.
                arguments.append('completionHandler: completionHandler')
                reply_statements = []
                cancel_statements = ['completionHandler.completeIfPending(failing: error)']

        def append_handler_call(base, await_keyword, typed_do, lends_inside=True, unsafe_keyword=''):
            if lends_inside:
                for name in lent_parameters:
                    result.append('%slet %s = decoder.lentBytes(%sPosition)\n' % (base, name, name))
            result.append('%sdo%s {\n' % (base, ' throws(InvalidMessage)' if typed_do else ''))
            assignment = 'let reply = ' if message.reply_parameters and not reply_value_type and not gives_completion_handler else ''
            call = ['%stry %s%smayThrowInvalidMessage(' % (assignment, unsafe_keyword, await_keyword)]
            if arguments:
                call.append('    target.%s(' % handler_function_name(message))
                call.append(',\n'.join(['        %s' % argument for argument in arguments]))
                call.append('    )')
            else:
                call.append('    target.%s()' % handler_function_name(message))
            call.append(')')
            for line in call:
                result.append('\n'.join(['%s    %s' % (base, part) for part in line.split('\n')]))
                result.append('\n')
            for statement in reply_statements:
                result.append('%s    %s\n' % (base, statement))
            result.append('%s} catch {\n' % base)
            result.append('%s    markMessageInvalid(error, on: %s)\n' % (base, invalid_message_target))
            for statement in cancel_statements:
                result.append('%s    %s\n' % (base, statement))
            result.append('%s}\n' % base)

        if runs_on_work_queue and receiver.has_attribute(SWIFT_ACTOR_ATTRIBUTE):
            # The actor's closure can't consume the ~Copyable arguments it captures, as the main actor's can't.
            for name in owned_parameter_names:
                result.append('        var %sOwned = Optional(%s)\n' % (name, name))
                arguments[arguments.index('%s: %s' % (name, name))] = '%s: %sOwned.take()!' % (name, name)
            # The lent bytes and the C++ objects that C++ decoded are in the region of the decoder, which C++ lends.
            lent_names = list(lent_parameters) + [name for name, swift_type, coder in decoded_parameters if coder and coder != LENT_BYTES_CODER and re.match(r'(WebCore|WebKit|IPC|WTF)\.', swift_type)]
            if lent_names:
                result.append('        // Safety: C++ lends these to this dispatch, which uses them only before it returns, on the actor\'s queue.\n')
            for name in lent_names:
                value = 'decoder.lentBytes(%sPosition)' % name if name in lent_parameters else name
                result.append('        nonisolated(unsafe) let %sLent = %s\n' % (name, value))
                arguments[arguments.index('%s: %s' % (name, name))] = '%s: %sLent' % (name, name)
            result.append('        target.assumeIsolated { target in\n')
            append_handler_call('            ', '', True, lends_inside=False, unsafe_keyword='unsafe ' if lent_names else '')
            result.append('        }\n')
        elif runs_on_work_queue:
            append_handler_call('        ', '', True)
        elif sync_handler:
            # The main actor's closure can't consume the ~Copyable arguments it captures, so each moves into an Optional
            # that the closure takes it out of.
            for name in owned_parameter_names:
                result.append('        var %sOwned = Optional(%s)\n' % (name, name))
                arguments[arguments.index('%s: %s' % (name, name))] = '%s: %sOwned.take()!' % (name, name)
            result.append('        MainActor.assumeIsolated {\n')
            if not implementation:
                result.append('            guard let target else {\n')
                result.append('                return\n')
                result.append('            }\n')
            append_handler_call('            ', '', True)
            result.append('        }\n')
        if sync_handler:
            if takes_swift_types:
                result.append('        return true\n')
            result.append('    }\n')
            if message.condition:
                try:
                    condition = swift_types.swift_condition(message.condition)
                except swift_types.UnmappableSwiftCondition as error:
                    raise Exception('ERROR: Message %s.%s is under a condition Swift cannot evaluate: %s' % (receiver.name, message.name, error))
                result.insert(message_start, '\n    #if %s' % condition)
                result.append('    #endif\n')
            continue

        result.append('        MainActor.assumeIsolated {\n')
        if not implementation:
            result.append('            guard let target else {\n')
            result.append('                return\n')
            result.append('            }\n')
        # Without the guard, the Task would be the closure's result, and so the unused result of assumeIsolated.
        result.append('            %sTask.immediateOnMainActor {\n' % ('_ = ' if implementation else ''))
        result.append('                await %s(\n' % invocation_class)
        result.append(',\n'.join(['                    %s: %s' % (name, stored_values[name]) for name in stored_names]))
        result.append('\n                )\n')
        result.append('                .run()\n')
        result.append('            }\n')
        result.append('        }\n')
        if takes_swift_types:
            result.append('        return true\n')
        result.append('    }\n')

        result.append('\n')
        result.append('    private final class %s {\n' % invocation_class)
        for parameter in stored:
            result.append('        private let %s\n' % parameter)
        result.append('\n')
        result.append('        init(\n')
        result.append(',\n'.join(['            %s' % parameter for parameter in stored]))
        result.append('\n        ) {\n')
        for name in stored_names:
            result.append('            self.%s = %s\n' % (name, name))
        result.append('        }\n')
        result.append('\n')
        result.append('        @MainActor\n')
        result.append('        func run() async {\n')
        append_handler_call('            ', 'await ', False)
        result.append('        }\n')
        result.append('    }\n')

        # The C++ dispatch of a message declared under #if only exists under that condition.
        if message.condition:
            try:
                condition = swift_types.swift_condition(message.condition)
            except swift_types.UnmappableSwiftCondition as error:
                raise Exception('ERROR: Message %s.%s is under a condition Swift cannot evaluate: %s' % (receiver.name, message.name, error))
            result.insert(message_start, '\n    #if %s' % condition)
            result.append('    #endif\n')

    implementation = receiver.is_swift_implementation()
    class_name = cxx_class_name
    result = main_result

    # No empty line opens the extension.
    if implementation and first_message_index < len(result) and result[first_message_index].startswith('\n'):
        if result[first_message_index] == '\n':
            del result[first_message_index]
        else:
            result[first_message_index] = result[first_message_index][1:]
    if emits_extension or not implementation:
        result.append('}\n')

    if receiver.swift_state:
        dispatch_class = swift_state_dispatch_class(receiver)
        if emits_extension:
            result.append('\n')
        result.append('// The dispatch of the receiver\'s messages that go to its Swift state, the target, which the receiver\'s generated C++\n')
        result.append('// keeps until the receiver goes, and calls with each of them on the queue it dispatches them on.\n')
        result.append('@_expose(Cxx)\n')
        result.append('final class %s {\n' % dispatch_class)
        result.append('    private let target: %s\n' % receiver.swift_state)
        result.append('\n')
        result.append('    private init(target: %s) {\n' % receiver.swift_state)
        result.append('        self.target = target\n')
        result.append('    }\n')
        result.append('\n')
        result.append('    @used\n')
        result.append('    static func create(_ receiver: %s) -> %s {\n' % (class_name, dispatch_class))
        result.append('        %s(target: receiver.state)\n' % dispatch_class)
        result.append('    }\n')
        result += state_result
        result.append('}\n')

    for message, reply_value_type, encoding_statements, ends_unsent in reply_values:
        cxx_encoded_reply = message.has_attribute(CXX_ENCODED_REPLY_ATTRIBUTE)
        reply_types = [] if cxx_encoded_reply else [swift_types.swift_type_and_coder(parameter.type)[0] for parameter in message.reply_parameters]
        if cxx_encoded_reply:
            send_parameter = 'encodedBy encode: (IPC.SwiftReplyEncoder) -> Void'
        elif not reply_types:
            send_parameter = ''
        elif len(reply_types) == 1:
            # An owned type's value (swift_types.is_owned_type) is ~Copyable, so the reply takes it over.
            send_parameter = '_ reply: %s%s' % ('consuming ' if swift_types.is_owned_type(message.reply_parameters[0].type) else '', reply_types[0])
        else:
            send_parameter = '_ reply: (%s)' % ', '.join('%s: %s' % (parameter.name, swift_type) for parameter, swift_type in zip(message.reply_parameters, reply_types))
        result.append('\n')
        if message.condition:
            result.append('#if %s\n' % swift_types.swift_condition(message.condition))
        result.append('struct %s: ~Copyable {\n' % reply_value_type)
        result.append('    private let replyEncoder: IPC.SwiftReplyEncoder\n')
        result.append('\n')
        result.append('    fileprivate init(replyEncoder: IPC.SwiftReplyEncoder) {\n')
        result.append('        self.replyEncoder = replyEncoder\n')
        result.append('    }\n')
        result.append('\n')
        if cxx_encoded_reply:
            result.append('    // C++ encodes the reply, with the encoder it is given.\n')
        result.append('    consuming func send(%s) {\n' % send_parameter)
        if cxx_encoded_reply:
            result.append('        encode(replyEncoder)\n')
        for statement in encoding_statements:
            result.append('        %s\n' % statement)
        result.append('        replyEncoder.send()\n')
        result.append('    }\n')
        if ends_unsent and not cxx_encoded_reply:
            # A main-thread handler passes its reply on to a callback as this function.
            if not reply_types:
                function_type = '() -> Void'
            elif len(reply_types) == 1:
                function_type = '(%s%s) -> Void' % ('consuming ' if swift_types.is_owned_type(message.reply_parameters[0].type) else '', reply_types[0])
            else:
                function_type = '((%s)) -> Void' % ', '.join('%s: %s' % (parameter.name, swift_type) for parameter, swift_type in zip(message.reply_parameters, reply_types))
            result.append('\n')
            result.append('    // send() as a completion handler, which sends the reply the first time it is called.\n')
            result.append('    consuming func completionHandler() -> %s {\n' % function_type)
            result.append('        var reply = Optional(self)\n')
            result.append('        return { reply.take()?.send(%s) }\n' % ('$0' if reply_types else ''))
            result.append('    }\n')
        result.append('\n')
        result.append('    deinit {\n')
        result.append('        replyEncoder.%s()\n' % ('endAsyncReply' if ends_unsent else 'cancel'))
        result.append('    }\n')
        result.append('}\n')
        if message.condition:
            result.append('#endif\n')

    for message, reply_class in completion_handler_replies:
        result.append('\n')
        if message.condition:
            result.append('#if %s\n' % swift_types.swift_condition(message.condition))
        result += swift_completion_handler_reply_class(receiver, message, reply_class)
        if message.condition:
            result.append('#endif\n')

    if not implementation:
        append_message_forwarder_creation(result, message_forwarder_class, ref_message_forwarder_class, class_name, weak_ref_class)
        if not swift_receiver_runs_on_work_queue(receiver) and not receiver.has_attribute(SWIFT_ACTOR_ATTRIBUTE):
            append_main_actor_target_access(result, class_name, weak_ref_class)
    if receiver.has_swift_receiver_owner():
        append_swift_receiver_owner_start(result, message_forwarder_class, class_name, receiver.swift_receiver_owner_provider)
    if receiver.is_recordable():
        result += generate_swift_recorded_messages(receiver)

    for destination in receiver.swift_sends:
        result.append(generate_swift_message_senders(class_name, destination, receiver.has_swift_receiver_owner()))

    if receiver.condition:
        result.append('#endif\n')
    if swift_build_enabled_by(receiver):
        result.append('#endif\n')

    return ''.join(result)


# The IPC::SwiftReceiverOwnerClient functions that the forwarder of a receiver with 'SwiftReceiverOwner' implements by
# calling the receiver's Swift methods of the same names.
SWIFT_RECEIVER_OWNER_CLIENT_FUNCTIONS = ['runScheduledWork', 'didStopReceiving', 'didStopWorkQueue']


def append_swift_receiver_owner_start(result, message_forwarder_class, class_name, provider):
    result.append('\n')
    result.append('extension %s {\n' % class_name)
    result.append('    // Starts receiving this receiver\'s messages, through its forwarder, which the owner keeps, and so this, until its\n')
    result.append('    // work queue stops.\n')
    if provider:
        result.append('    // The owner is the one that provider gives.\n')
        result.append('    func startReceiving(on provider: %s) {\n' % (provider.replace('::', '.') if '::' in provider else 'WebKit.' + provider))
        result.append('        IPC.startSwiftReceiver(provider, WebKit.%s.create(target: self))\n' % message_forwarder_class)
    else:
        result.append('    func startReceiving(on owner: IPC.SwiftReceiverOwner) {\n')
        result.append('        IPC.startSwiftReceiver(owner, WebKit.%s.create(target: self))\n' % message_forwarder_class)
    result.append('    }\n')
    result.append('}\n')


# A main-thread receiver reached on the main actor from a nonisolated member, as message dispatch reaches it: the
# receiver goes through its weak box, and assumeIsolated traps off the main thread before the box's target is loaded.
def append_main_actor_target_access(result, class_name, weak_ref_class):
    result.append('\n')
    result.append('extension %s {\n' % class_name)
    result.append('    @_expose(!Cxx)\n')
    result.append('    nonisolated func withMainActorTarget(_ body: @MainActor @Sendable (%s) -> Void) {\n' % class_name)
    result.append('        let weakRefContainer = %s(target: self)\n' % weak_ref_class)
    result.append('        MainActor.assumeIsolated {\n')
    result.append('            guard weakRefContainer.hasMessageTarget() else {\n')
    result.append('                return\n')
    result.append('            }\n')
    result.append('            body(weakRefContainer.messageTarget())\n')
    result.append('        }\n')
    result.append('    }\n')
    result.append('}\n')


def append_message_forwarder_creation(result, message_forwarder_class, ref_message_forwarder_class, class_name, weak_ref_class):
    result.append('\n')
    result.append('extension WebKit.%s {\n' % (message_forwarder_class))
    result.append('    static func create(target: %s) -> %s {\n' % (class_name, ref_message_forwarder_class))
    result.append('        let weakRefContainer = %s(target: target)\n' % (weak_ref_class))
    result.append('        // Safety: we\'re creating a pointer which will immediately be stored in a\n')
    result.append('        // proper ref-counted reference on the C++ side before this call returns.\n')
    result.append('        // Workaround for rdar://163107752.\n')
    result.append('        return unsafe WebKit.%s.createFromWeak(\n' % (message_forwarder_class))
    result.append('            OpaquePointer(\n')
    result.append('                Unmanaged.passRetained(weakRefContainer).toOpaque()\n')
    result.append('            )\n')
    result.append('        )\n')
    result.append('    }\n')
    result.append('}\n')


# The reply parameters of a message with an asynchronous reply that Swift can send, with their Swift types and coders.
def swift_async_reply_coders(message):
    if any(parameter.attributes for parameter in message.reply_parameters):
        raise swift_types.UnmappableSwiftType(message.name)
    # The reply is passed as an optional, which a ~Copyable value cannot be in a tuple.
    if any(swift_types.is_owned_type(parameter.type) for parameter in message.reply_parameters):
        raise swift_types.UnmappableSwiftType(message.name)
    return [swift_types.swift_type_and_coder(parameter.type) for parameter in message.reply_parameters]


# The messages of a receiver that Swift can send, each with its argument coders and its reply coders (None without a
# reply): those whose arguments all have Swift forms, without a reply, or with an asynchronous one and
# 'SwiftSendsWithReply', which says that the reply's types have Swift forms too.
def swift_sendable_messages(destination):
    messages = []
    for message in destination.messages:
        if message.is_async_reply or message.has_attribute(SYNCHRONOUS_ATTRIBUTE):
            continue
        if message.reply_parameters is not None and not message.has_attribute(SWIFT_SENDS_WITH_REPLY_ATTRIBUTE):
            continue
        if message.has_attribute(SENT_FROM_CXX_ATTRIBUTE):
            continue
        if any(parameter.attributes for parameter in message.parameters):
            continue
        try:
            coders = [swift_types.swift_type_and_coder(parameter.type) for parameter in message.parameters]
        except swift_types.UnmappableSwiftType:
            continue
        reply_coders = None
        if message.reply_parameters is not None:
            try:
                reply_coders = swift_async_reply_coders(message)
            except swift_types.UnmappableSwiftType:
                raise Exception("ERROR: Message %s.%s has '%s', but its reply has a parameter with attributes, or a type that a Swift sender can't decode: one without a Swift form, or a non-copyable one" % (destination.name, message.name, SWIFT_SENDS_WITH_REPLY_ATTRIBUTE))
        messages.append((message, coders, reply_coders))
    return messages


# The type the completion handler of a message with an asynchronous reply takes: the reply's values, or nil for a cancelled
# reply. A message without reply values has a handler without a parameter, which is called for a cancelled reply too, as
# a C++ completion handler is.
def swift_async_reply_handler_parameter(message, reply_coders):
    if not reply_coders:
        return ''
    if len(reply_coders) == 1:
        return '%s?' % reply_coders[0][0]
    return '(%s)?' % ', '.join('%s: %s' % (parameter.name, swift_type) for parameter, (swift_type, _) in zip(message.reply_parameters, reply_coders))


# The statements that send a message with an asynchronous reply, with a closure that decodes its reply for the completion
# handler (IPC.SwiftReplyEncoder.sendWithAsyncReply(decodingReplyWith:completionHandler:)).
def swift_async_reply_sending(message, reply_coders):
    result = []
    if not reply_coders:
        result.append('            return ipcEncoder.sendWithAsyncReply(decodingReplyWith: { _ in }, completionHandler: { _ in ipcCompletionHandler() })\n')
        return result
    result.append('            return ipcEncoder.sendWithAsyncReply(decodingReplyWith: { ipcDecoder in\n')
    for parameter, (swift_type, coder) in zip(message.reply_parameters, reply_coders):
        result.append('                let %s: %s = try %s.decode(from: &ipcDecoder)\n' % (parameter.name, swift_type, coder))
    values = ', '.join('%s: %s' % (parameter.name, parameter.name) for parameter in message.reply_parameters)
    result.append('                return %s\n' % (message.reply_parameters[0].name if len(reply_coders) == 1 else '(%s)' % values))
    result.append('            }, completionHandler: ipcCompletionHandler)\n')
    return result


# The first lines of a Swift sender: a sender with a reply returns whether the message was sent, which a caller may ignore.
def swift_sender_declaration(message, parameters, has_reply):
    return '%s        static func %s(%s)%s {\n' % ('        @discardableResult\n' if has_reply else '', handler_function_name(message), ', '.join(parameters), ' -> Bool' if has_reply else '')


# For a Swift receiver with 'SwiftSends=', a function for each message of the destination that Swift can send, in a
# namespace nested in the receiver, which encodes the arguments as C++ would and sends the message on the connection.
def generate_swift_message_senders(class_name, destination, on_owner=False):
    result = []
    result.append('\n')
    if destination.condition:
        result.append('#if %s\n' % swift_types.swift_condition(destination.condition))
    result.append('extension %s {\n' % class_name)
    result.append('    // The %s messages that Swift sends.\n' % destination.name)
    result.append('    enum %sMessages {\n' % destination.name)
    for message, coders, reply_coders in swift_sendable_messages(destination):
        if message.condition:
            result.append('        #if %s\n' % swift_types.swift_condition(message.condition))
        parameters = ['on ipcConnection: IPC.Connection', 'to ipcDestinationID: UInt64']
        for parameter, (swift_type, _) in zip(message.parameters, coders):
            ownership = 'consuming ' if swift_types.is_owned_type(parameter.type) else ''
            parameters.append('%s: %s%s' % (parameter.name, ownership, swift_type))
        has_reply = reply_coders is not None
        if has_reply:
            parameters.append('completionHandler ipcCompletionHandler: @escaping @Sendable (%s) -> Void' % swift_async_reply_handler_parameter(message, reply_coders))
        result.append(swift_sender_declaration(message, parameters, has_reply))
        if has_reply:
            can_dispatch_out_of_order = 'true' if message.has_attribute(REPLY_CAN_DISPATCH_OUT_OF_ORDER_ATTRIBUTE) else 'false'
            result.append('            let ipcEncoder = IPC.SwiftReplyEncoder.createForAsyncMessage(ipcConnection, .%s_%s, ipcDestinationID, %s)\n' % (destination.name, message.name, can_dispatch_out_of_order))
        else:
            result.append('            let ipcEncoder = IPC.SwiftReplyEncoder.createForMessage(ipcConnection, .%s_%s, ipcDestinationID)\n' % (destination.name, message.name))
        for parameter, (_, coder) in zip(message.parameters, coders):
            result.append('            %s.encode(%s, to: ipcEncoder)\n' % (coder, parameter.name))
        if has_reply:
            result += swift_async_reply_sending(message, reply_coders)
        else:
            result.append('            ipcEncoder.send()\n')
        result.append('        }\n')
        if on_owner:
            # The same, on the connection of the receiver's owner (IPC::SwiftReceiverOwner).
            owner_parameters = ['on owner: IPC.SwiftReceiverOwner'] + parameters[1:]
            arguments = ['on: owner.connection()', 'to: ipcDestinationID'] + ['%s: %s' % (parameter.name, parameter.name) for parameter in message.parameters]
            if has_reply:
                arguments.append('completionHandler: ipcCompletionHandler')
            result.append(swift_sender_declaration(message, owner_parameters, has_reply))
            result.append('            %s%s(%s)\n' % ('return ' if has_reply else '', handler_function_name(message), ', '.join(arguments)))
            result.append('        }\n')
        if message.condition:
            result.append('        #endif\n')
    result.append('    }\n')
    result.append('}\n')
    if destination.condition:
        result.append('#endif\n')
    return ''.join(result)


def generate_message_names_header(receivers):
    result = []
    result.append(_license_header)
    result.append('\n')
    result.append('#pragma once\n')
    result.append('\n')
    result.append('#include <algorithm>\n')
    result.append('#include <array>\n')
    result.append('#include <type_traits>\n')
    result.append('#include <wtf/EnumTraits.h>\n')
    result.append('#include <wtf/text/ASCIILiteral.h>\n')
    result.append('\n')
    result.append('namespace IPC {\n')
    result.append('\n')
    result.append('enum class ProcessName : uint8_t {\n')
    for name in PROCESS_NAMES:
        result.append('    %s,\n' % name)
    result.append('    Unknown\n')
    result.append('};\n')
    result.append('\n')
    result.append('enum class ReceiverName : uint8_t {')
    result.append('\n    ')
    enums = ['%s = %d' % (e, v) for v, e in enumerate(get_receiver_enumerators(receivers), 1)]
    result.append('\n    , '.join(enums))
    result.append('\n    , Invalid = %d' % (len(enums) + 1))
    result.append('\n};\n')
    result.append('\n')

    result.append('enum class MessageName : uint16_t {\n')
    message_enumerators = get_message_enumerators(receivers)
    has_any_async_reply = any(e.has_async_reply() for e in message_enumerators)
    seen_synchronous = False
    seen_async_reply = False
    for (condition, synchronous, has_async_reply), enumerators in itertools.groupby(message_enumerators, lambda e: (e.condition(), e.synchronous(), e.has_async_reply())):
        if not synchronous and has_async_reply and not seen_async_reply:
            result.append('    FirstAsyncWithReply,\n')
            result.append('    LastAsyncWithoutReply = FirstAsyncWithReply - 1,\n')
            seen_async_reply = True
        if synchronous and not seen_synchronous:
            result.append('    FirstSynchronous,\n')
            result.append('    LastAsynchronous = FirstSynchronous - 1,\n')
            seen_synchronous = True
        if condition:
            result.append('#if %s\n' % condition)
        for enumerator in enumerators:
            result.append('    %s,\n' % enumerator)
        if condition:
            result.append('#endif\n')
    result.append('    Count,\n')
    result.append('    Invalid = Count,\n')
    result.append('    Last = Count - 1\n')
    result.append('};\n')
    result.append('\n')
    result.append('namespace Detail {\n')
    result.append('struct MessageDescription {\n')
    result.append('    ASCIILiteral description;\n')
    result.append('    ReceiverName receiverName;\n')
    for fname, _ in sorted(attributes_to_generate_validators.items()):
        result.append('    bool %s : 1;\n' % fname)
    result.append('    bool isAsyncReply : 1;\n')
    result.append('    ProcessName dispatchedFrom;\n')
    result.append('    ProcessName dispatchedTo;\n')
    result.append('};\n')
    result.append('\n')
    result.append('using MessageDescriptionsArray = std::array<MessageDescription, static_cast<size_t>(MessageName::Count) + 1>;\n')
    result.append('extern const MessageDescriptionsArray messageDescriptions;\n\n')
    result.append('}\n')
    result.append('\n')
    fnames = [('ReceiverName', 'receiverName'), ('ASCIILiteral', 'description')]
    fnames += [('bool', fname) for fname, _ in sorted(attributes_to_generate_validators.items())]
    for returnType, fname in fnames:
        result.append('inline %s %s(MessageName messageName)\n' % (returnType, fname))
        result.append('{\n')
        result.append('    messageName = std::min(messageName, MessageName::Last);\n')
        result.append('    return Detail::messageDescriptions[static_cast<size_t>(messageName)].%s;\n' % fname)
        result.append('}\n')
        result.append('\n')
    result.append('inline bool messageIsReplyToAsyncWithReply(MessageName messageName)\n')
    result.append('{\n')
    result.append('    messageName = std::min(messageName, MessageName::Last);\n')
    result.append('    return Detail::messageDescriptions[static_cast<size_t>(messageName)].isAsyncReply;\n')
    result.append('}\n')
    result.append('\n')
    result.append('constexpr bool messageIsSync(MessageName name)\n')
    result.append('{\n')
    if seen_synchronous:
        result.append('    return name >= MessageName::FirstSynchronous;\n')
    else:
        result.append('    UNUSED_PARAM(name);\n')
        result.append('    return false;\n')
    result.append('}\n')
    result.append('\n')
    result.append('constexpr bool messageIsAsyncWithReply(MessageName name)\n')
    result.append('{\n')
    if not has_any_async_reply:
        result.append('    UNUSED_PARAM(name);\n')
        result.append('    return false;\n')
    elif seen_synchronous:
        result.append('    return name >= MessageName::FirstAsyncWithReply && name < MessageName::FirstSynchronous;\n')
    else:
        result.append('    return name >= MessageName::FirstAsyncWithReply && name <= MessageName::Last;\n')
    result.append('}\n')
    result.append('\n')
    result.append('ASCIILiteral processLiteral(ProcessName);\n')
    result.append('ASCIILiteral dispatchedFrom(MessageName);\n')
    result.append('ASCIILiteral dispatchedTo(MessageName);\n')
    result.append('\n')
    result.append('} // namespace IPC\n')
    result.append('\n')
    result.append('namespace WTF {\n')
    result.append('\n')
    result.append('template<> constexpr bool isValidEnum<IPC::MessageName>(std::underlying_type_t<IPC::MessageName> messageName)\n')
    result.append('{\n')
    result.append('    return messageName <= std::to_underlying(IPC::MessageName::Last);\n')
    result.append('}\n')
    result.append('\n')
    result.append('} // namespace WTF\n')
    return ''.join(result)


def generate_message_names_implementation(receivers):
    result = []
    result.append(_license_header)
    result.append('\n')
    result.append('#include "config.h"\n')
    result.append('#include "MessageNames.h"\n')
    result.append('\n')
    result.append('namespace IPC::Detail {\n')
    result.append('\n')
    result.append('const MessageDescriptionsArray messageDescriptions {\n')

    message_enumerators = get_message_enumerators(receivers)
    for condition, enumerators in itertools.groupby(message_enumerators, lambda e: e.condition()):
        if condition:
            result.append('#if %s\n' % condition)
        for enumerator in enumerators:
            result.append('    MessageDescription { "%s"_s, ReceiverName::%s' % (enumerator, enumerator.receiver.name))
            for attr_list in sorted(attributes_to_generate_validators.values()):
                value = "true" if (set(attr_list).intersection(set(enumerator.messages[0].attributes).union(set(enumerator.receiver.attributes))) and not enumerator.messages[0].is_async_reply) else "false"
                result.append(', %s' % value)
            result.append(', %s' % ("true" if enumerator.messages[0].is_async_reply else "false"))
            if enumerator.messages[0].is_async_reply:
                result.append(', ProcessName::%s' % process_name_enumerator(enumerator.receiver.receiver_dispatched_to))
                result.append(', ProcessName::%s' % process_name_enumerator(enumerator.receiver.receiver_dispatched_from))
            else:
                result.append(', ProcessName::%s' % process_name_enumerator(enumerator.receiver.receiver_dispatched_from))
                result.append(', ProcessName::%s' % process_name_enumerator(enumerator.receiver.receiver_dispatched_to))
            result.append(' },\n')
        if condition:
            result.append('#endif\n')
    result.append('    MessageDescription { "<invalid message name>"_s, ReceiverName::Invalid%s, false, ProcessName::Unknown, ProcessName::Unknown }\n' % (", false" * len(attributes_to_generate_validators)))
    result.append('};\n')
    result.append('\n')
    result.append('} // namespace IPC::Detail\n')
    result.append('\n')
    result.append('namespace IPC {\n')
    result.append('\n')
    result.append('ASCIILiteral processLiteral(ProcessName name)\n')
    result.append('{\n')
    result.append('    switch (name) {\n')
    for name in PROCESS_NAMES:
        result.append('    case ProcessName::%s:\n' % name)
        result.append('        return "%s";\n' % name)
    result.append('    case ProcessName::Unknown:\n')
    result.append('        return "Unknown";\n')
    result.append('    default:\n')
    result.append('        RELEASE_ASSERT_NOT_REACHED();\n')
    result.append('    }\n')
    result.append('};\n')
    result.append('\n')
    result.append('ASCIILiteral dispatchedFrom(MessageName name)\n')
    result.append('{\n')
    result.append('    return processLiteral(Detail::messageDescriptions[static_cast<size_t>(name)].dispatchedFrom);\n')
    result.append('};\n')
    result.append('\n')
    result.append('ASCIILiteral dispatchedTo(MessageName name)\n')
    result.append('{\n')
    result.append('    return processLiteral(Detail::messageDescriptions[static_cast<size_t>(name)].dispatchedTo);\n')
    result.append('};\n')
    result.append('\n')
    result.append('} // namespace IPC\n')
    return ''.join(result)


def generate_js_value_conversion_function(result, receivers, function_name, decoder_function_name, argument_type, predicate=lambda message: True):
    result.append('std::optional<JSC::JSValue> %s(JSC::JSGlobalObject* globalObject, MessageName name, Decoder& decoder)' % function_name)
    result.append('{')
    result.append('    switch (name) {')
    for receiver in receivers:
        if receiver.has_attribute(BUILTIN_ATTRIBUTE):
            continue
        if receiver.condition:
            result.append('#if %s' % receiver.condition)
        previous_message_condition = None
        for message in receiver.messages:
            if not predicate(message):
                continue
            if previous_message_condition != message.condition:
                if previous_message_condition:
                    result.append('#endif')
                if message.condition:
                    result.append('#if %s' % message.condition)
            previous_message_condition = message.condition
            result.append('    case MessageName::%s_%s:' % (receiver.name, message.name))
            result.append('        return %s<MessageName::%s_%s>(globalObject, decoder);' % (decoder_function_name, receiver.name, message.name))
        if previous_message_condition:
            result.append('#endif')
        if receiver.condition:
            result.append('#endif')
    result.append('    default:')
    result.append('        break;')
    result.append('    }')
    result.append('    return std::nullopt;')
    result.append('}')


def argument_descriptions_receiver_condition(receiver):
    if receiver.has_attribute(DESCRIBE_ARGUMENTS_ON_EVERY_PORT_ATTRIBUTE):
        return None
    return receiver.condition


def generate_js_argument_descriptions(receivers, function_name, arguments_from_message):
    result = []
    result.append('std::optional<Vector<ArgumentDescription>> %s(MessageName name)' % function_name)
    result.append('{')
    result.append('    switch (name) {')
    for receiver in receivers:
        if receiver.has_attribute(BUILTIN_ATTRIBUTE):
            continue
        condition = argument_descriptions_receiver_condition(receiver)
        if condition:
            result.append('#if %s' % condition)
        previous_message_condition = None
        for message in receiver.messages:
            if message.has_attribute(BUILTIN_ATTRIBUTE):
                continue
            argument_list = arguments_from_message(message)
            if argument_list is None:
                continue
            if previous_message_condition != message.condition:
                if previous_message_condition:
                    result.append('#endif')
                if message.condition:
                    result.append('#if %s' % message.condition)
            previous_message_condition = message.condition
            result.append('    case MessageName::%s_%s:' % (receiver.name, message.name))

            if not len(argument_list):
                result.append('        return Vector<ArgumentDescription> { };')
                continue

            result.append('        return Vector<ArgumentDescription> {')
            for argument in argument_list:
                result.append('            { "%s"_s, "%s"_s },' % (argument.name, argument.type))
            result.append('        };')
        if previous_message_condition:
            result.append('#endif')
        if condition:
            result.append('#endif')
    result.append('    default:')
    result.append('        break;')
    result.append('    }')
    result.append('    return std::nullopt;')
    result.append('}')
    return result


def header_and_condition_from_parameter(parameter, message, receiver):
    type = parameter.type
    if type.startswith('std::optional<') and type.endswith('>'):
        type = type[14: len(type) - 1]
    headers = []
    for header in headers_for_type(type, True):
        conditions = []
        if message.condition is not None:
            conditions.append(message.condition)
        if receiver.condition is not None:
            conditions.append(receiver.condition)
        headers.append((header, ' && '.join(conditions)))
    return headers


def generate_message_argument_description_implementation(receivers, receiver_headers):
    result = []
    result.append(_license_header)
    result.append('#include "config.h"')
    result.append('#include "MessageArgumentDescriptions.h"')
    result.append('')
    result.append('#include "JSIPCBinding.h"')
    result.append('#include "MessageNames.h"')
    result.append('')
    result.append('#if ENABLE(IPC_TESTING_API) || !LOG_DISABLED')
    result.append('')
    result.append('namespace IPC {')
    result.append('')
    result.append('#if ENABLE(IPC_TESTING_API)')
    result.append('')

    generate_js_value_conversion_function(result, receivers, 'jsValueForArguments', 'jsValueForDecodedMessage', 'Arguments')

    result.append('')

    generate_js_value_conversion_function(result, receivers, 'jsValueForReplyArguments', 'jsValueForDecodedMessageReply', 'ReplyArguments', lambda message: message.reply_parameters is not None)

    result.append('')
    result.append('Vector<ASCIILiteral> serializedIdentifiers()')
    result.append('{')
    result.append('    return {')

    for identifier in serialized_identifiers():
        result.append('        "' + identifier + '"_s,')

    result.append('    };')
    result.append('}')

    result.append('')
    result.append('#endif // ENABLE(IPC_TESTING_API)')
    result.append('')

    result += generate_js_argument_descriptions(receivers, 'messageArgumentDescriptions', lambda message: message.parameters)

    result.append('')

    result += generate_js_argument_descriptions(receivers, 'messageReplyArgumentDescriptions', lambda message: message.reply_parameters)

    result.append('')

    result.append('} // namespace WebKit')
    result.append('')
    result.append('#endif // ENABLE(IPC_TESTING_API) || !LOG_DISABLED')
    result.append('')
    return '\n'.join(result)
