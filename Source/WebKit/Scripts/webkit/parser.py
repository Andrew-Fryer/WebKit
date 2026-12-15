# Copyright (C) 2010-2017 Apple Inc. All rights reserved.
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

import copy
import re

from webkit import model


def combine_condition(conditions):
    if conditions:
        if len(conditions) == 1:
            return conditions[0]
        else:
            return bracket_if_needed(' && '.join(map(bracket_if_needed, conditions)))
    else:
        return None


def bracket_if_needed(condition):
    if re.match(r'.*(&&|\|\|).*', condition):
        return '(%s)' % condition
    else:
        return condition


def parse(file):
    receiver_enabled_by = None
    receiver_enabled_by_exception = False
    receiver_enabled_by_conjunction = None
    receiver_dispatched_from = None
    receiver_dispatched_to = None
    receiver_dispatched_from_exception = False
    receiver_dispatched_to_exception = False
    receiver_attributes = None
    shared_preferences_needs_connection = False
    swift_receiver = False
    swift_receiver_build_enabled_by = None
    swift_receiver_state_lender = None
    swift_state = None
    swift_target = None
    swift_types = False
    swift_implementation = False
    describe_arguments_on_every_port = False
    swift_receiver_owner = False
    swift_receiver_owner_provider = None
    recordable = False
    swift_actor = False
    cxx_senders = False
    cxx_senders_enabled_by = None
    cxx_stream_senders_destination = None
    swift_destination_id = False
    cxx_decoded_takers = False
    messages_from = None
    swift_sends = None
    destination = None
    messages = []
    conditions = []
    master_condition = None
    receiver_name = None
    superclass = []
    namespace = "WebKit"
    file_contents = file.readlines()
    match = re.search(r'\s*\[\s*(?P<extended_attributes>.*?)\s*\]\s*.*messages -> ', "".join(file_contents).replace("\n", " "), re.MULTILINE)
    if match:
        extended_attributes = re.split(r'\s*,\s*', match.group('extended_attributes'))
        for attribute in extended_attributes:
            match = re.match(r'(?P<name>\w+)\s*=\s*(?P<value>.+)', attribute)
            if match:
                if match.group('name') == 'EnabledBy':
                    (receiver_enabled_by, receiver_enabled_by_conjunction) = parse_enabled_by_string(match.group('value'))
                    continue
                if match.group('name') == 'DispatchedFrom':
                    receiver_dispatched_from = parse_process_name_string(match.group('value'))
                    continue
                if match.group('name') == 'DispatchedTo':
                    receiver_dispatched_to = parse_process_name_string(match.group('value'))
                    continue
                if match.group('name') == 'SwiftReceiverBuildEnabledBy':
                    swift_receiver_build_enabled_by = match.group('value')
                    continue
                if match.group('name') == 'SwiftReceiverStateLender':
                    swift_receiver_state_lender = match.group('value')
                    continue
                if match.group('name') == model.SWIFT_STATE_ATTRIBUTE:
                    swift_state = match.group('value')
                    continue
                if match.group('name') == model.SWIFT_TARGET_ATTRIBUTE:
                    swift_target = match.group('value')
                    continue
                if match.group('name') == 'ReceiverName':
                    receiver_name = match.group('value')
                    continue
                if match.group('name') == 'MessagesFrom':
                    messages_from = match.group('value')
                    continue
                if match.group('name') == model.CXX_SENDERS_ATTRIBUTE:
                    cxx_senders = True
                    cxx_senders_enabled_by = match.group('value')
                    continue
                if match.group('name') == model.CXX_STREAM_SENDERS_ATTRIBUTE:
                    cxx_stream_senders_destination = match.group('value')
                    continue
                if match.group('name') == 'SwiftSends':
                    swift_sends = match.group('value').split()
                    continue
                if match.group('name') == model.SWIFT_RECEIVER_OWNER_ATTRIBUTE:
                    swift_receiver_owner = True
                    swift_receiver_owner_provider = match.group('value')
                    continue
                raise Exception("ERROR: Unknown extended attribute  '%s'" % attribute)
            elif attribute == 'SharedPreferencesNeedsConnection':
                shared_preferences_needs_connection = True
                continue
            elif attribute == 'ExceptionForEnabledBy':
                receiver_enabled_by_exception = True
                continue
            elif attribute == 'ExceptionForDispatchedFrom':
                receiver_dispatched_from_exception = True
                continue
            elif attribute == 'ExceptionForDispatchedTo':
                receiver_dispatched_to_exception = True
                continue
            elif attribute == 'SwiftReceiver':
                swift_receiver = True
                continue
            elif attribute == 'SwiftTypes':
                swift_types = True
                continue
            elif attribute == model.SWIFT_IMPLEMENTATION_ATTRIBUTE:
                swift_implementation = True
                continue
            elif attribute == model.SWIFT_RECEIVER_OWNER_ATTRIBUTE:
                swift_receiver_owner = True
                continue
            elif attribute == model.DESCRIBE_ARGUMENTS_ON_EVERY_PORT_ATTRIBUTE:
                describe_arguments_on_every_port = True
                continue
            elif attribute == model.RECORDABLE_ATTRIBUTE:
                recordable = True
                continue
            elif attribute == model.SWIFT_ACTOR_ATTRIBUTE:
                swift_actor = True
                continue
            elif attribute == model.CXX_SENDERS_ATTRIBUTE:
                cxx_senders = True
                continue
            elif attribute == model.SWIFT_DESTINATION_ID_ATTRIBUTE:
                swift_destination_id = True
                continue
            elif attribute == model.CXX_DECODED_TAKERS_ATTRIBUTE:
                cxx_decoded_takers = True
                continue
            raise Exception("ERROR: Unknown extended attribute: '%s'" % attribute)
    if receiver_enabled_by and receiver_enabled_by_exception:
        raise Exception("ERROR: 'ExceptionForEnabledBy' cannot be used together with 'EnabledBy=%s'" % receiver_enabled_by)
    if swift_receiver and swift_receiver_build_enabled_by:
        raise Exception("ERROR: 'SwiftReceiver' cannot be used together with 'SwiftReceiverBuildEnabledBy=%s'" % swift_receiver_build_enabled_by)
    swift_implementation_build_enabled_by = None
    if swift_implementation and swift_receiver_build_enabled_by:
        swift_implementation_build_enabled_by = swift_receiver_build_enabled_by
        swift_receiver_build_enabled_by = None

    for line in file_contents:
        line = line.strip()
        match = re.search(r'messages -> (?P<namespace>[A-Za-z]+)::(?P<destination>[A-Za-z_0-9]+) \s*(?::\s*(?P<superclass>.*?) \s*)?(?:(?P<attributes>.*?)\s+)?{', line)
        if not match:
            match = re.search(r'messages -> (?P<destination>[A-Za-z_0-9]+) \s*(?::\s*(?P<superclass>.*?) \s*)?(?:(?P<attributes>.*?)\s+)?{', line)
        else:
            if match.group('namespace'):
                namespace = match.group('namespace')
        if match:
            receiver_attributes = parse_attributes_string(match.group('attributes'))
            if match.group('superclass'):
                superclass = match.group('superclass')
                if receiver_enabled_by:
                    raise Exception("ERROR: EnabledBy is not supported for a message receiver with a superclass")
            if conditions:
                master_condition = conditions
                conditions = []
            destination = match.group('destination')
            continue
        if line.startswith('#'):
            if line.startswith('#if '):
                conditions.append(line[4:])
            elif line.startswith('#endif') and conditions:
                conditions.pop()
            elif line.startswith('#else') or line.startswith('#elif'):
                raise Exception("ERROR: '%s' is not supported in the *.in files" % line)
            continue
        match = re.search(r'(?:\[(.*)\] (?:.* )?)?([A-Za-z_0-9]+)\((.*?)\)(?:(?:\s+->\s+)\((.*?)\))?(?:\s+(.*))?', line)
        if match:
            options_string, name, parameters_string, reply_parameters_string, attributes_string = match.groups()
            if parameters_string:
                parameters = parse_parameters_string(parameters_string)
                for parameter in parameters:
                    parameter.condition = combine_condition(conditions)
            else:
                parameters = []

            validator = None
            enabled_by = None
            enabled_by_exception = False
            enabled_by_conjunction = None
            coalescing_key_indices = None
            if options_string:
                # Split by comma, but not if inside parentheses (like interface level parsing)
                # Use regex with negative lookahead to avoid splitting on commas inside parentheses
                annotations = re.split(r',\s*(?![^()]*\))', options_string)

                for annotation in annotations:
                    annotation = annotation.strip()
                    if not annotation:  # Skip empty annotations
                        continue

                    # Process each annotation type with inline validation (like interface level)
                    match = re.match(r'Validator=(.+)', annotation)
                    if match:
                        validator = match.group(1)
                        continue
                    match = re.match(r'EnabledBy=([\w \&\|]+)', annotation)
                    if match:
                        (enabled_by, enabled_by_conjunction) = parse_enabled_by_string(match.group(1))
                        continue
                    if annotation == 'ExceptionForEnabledBy':
                        enabled_by_exception = True
                        continue
                    if annotation == 'DeferSendingIfSuspended':
                        coalescing_key_indices = []
                        continue
                    match = re.match(r'DeferSendingIfSuspendedWithCoalescingKeys=\((.+)\)', annotation)
                    if match:
                        coalescing_key_indices = parse_coalescing_keys(match.group(1), [parameter.name for parameter in parameters])
                        continue
                    raise Exception("ERROR: Unknown annotation '%s' in message '%s'" % (annotation, name))

            if enabled_by and enabled_by_exception:
                raise Exception("ERROR: 'ExceptionForEnabledBy' cannot be used together with 'EnabledBy=%s'" % enabled_by)

            attributes = parse_attributes_string(attributes_string)

            if reply_parameters_string:
                reply_parameters = parse_parameters_string(reply_parameters_string)
                for reply_parameter in reply_parameters:
                    reply_parameter.condition = combine_condition(conditions)
            elif reply_parameters_string == '':
                reply_parameters = []
            else:
                reply_parameters = None

            if coalescing_key_indices is not None and reply_parameters is not None:
                raise Exception(f"ERROR: DeferSendingIfSuspended not supported for message {name} since it contains reply parameters")

            messages.append(model.Message(name, parameters, reply_parameters, attributes, combine_condition(conditions), validator, enabled_by, enabled_by_exception, enabled_by_conjunction, coalescing_key_indices))
            continue
        if messages_from and destination:
            match = re.fullmatch(r'([A-Za-z_0-9]+)((?:\s+[A-Za-z_0-9]+)*)', line)
            if match:
                messages.append(MessageReference(match.group(1), parse_attributes_string(match.group(2).strip()), combine_condition(conditions)))

    if receiver_dispatched_from and receiver_dispatched_from_exception:
        raise Exception("ERROR: 'ExceptionForDispatchedFrom' cannot be used together with 'DispatchedFrom=%s'" % receiver_dispatched_from)
    if receiver_dispatched_to and receiver_dispatched_to_exception:
        raise Exception("ERROR: 'ExceptionForDispatchedTo' cannot be used together with 'DispatchedTo=%s'" % receiver_dispatched_to)

    if swift_implementation:
        receiver_attributes = (receiver_attributes or []) + [model.SWIFT_IMPLEMENTATION_ATTRIBUTE]
    if describe_arguments_on_every_port:
        receiver_attributes = (receiver_attributes or []) + [model.DESCRIBE_ARGUMENTS_ON_EVERY_PORT_ATTRIBUTE]
    if swift_receiver_owner:
        receiver_attributes = (receiver_attributes or []) + [model.SWIFT_RECEIVER_OWNER_ATTRIBUTE]
    if cxx_senders:
        receiver_attributes = (receiver_attributes or []) + [model.CXX_SENDERS_ATTRIBUTE]
    if recordable:
        receiver_attributes = (receiver_attributes or []) + [model.RECORDABLE_ATTRIBUTE]
    if swift_actor:
        receiver_attributes = (receiver_attributes or []) + [model.SWIFT_ACTOR_ATTRIBUTE]
    if swift_destination_id:
        receiver_attributes = (receiver_attributes or []) + [model.SWIFT_DESTINATION_ID_ATTRIBUTE]
    if cxx_decoded_takers:
        receiver_attributes = (receiver_attributes or []) + [model.CXX_DECODED_TAKERS_ATTRIBUTE]
    receiver = model.MessageReceiver(destination, superclass, receiver_attributes, receiver_enabled_by, receiver_enabled_by_exception, receiver_enabled_by_conjunction, receiver_dispatched_from, receiver_dispatched_from_exception, receiver_dispatched_to, receiver_dispatched_to_exception, shared_preferences_needs_connection, messages, combine_condition(master_condition), namespace, swift_receiver, swift_receiver_build_enabled_by, receiver_name, swift_types, swift_receiver_state_lender, messages_from, swift_sends, swift_receiver_owner_provider, swift_state, swift_implementation_build_enabled_by, swift_target)
    if cxx_senders:
        if receiver.has_attribute(model.STREAM_ATTRIBUTE):
            raise Exception("ERROR: Receiver %s has '%s', which is for receivers whose messages are sent on an IPC::Connection" % (destination, model.CXX_SENDERS_ATTRIBUTE))
        for message in messages:
            for parameter in message.parameters:
                if parameter.name in ('connection', 'destinationID'):
                    raise Exception("ERROR: Message %s.%s has a parameter named '%s', which its C++ sender ('%s') takes itself" % (destination, message.name, parameter.name, model.CXX_SENDERS_ATTRIBUTE))
        receiver.cxx_senders_enabled_by = cxx_senders_enabled_by
    if cxx_stream_senders_destination:
        if not receiver.has_attribute(model.STREAM_ATTRIBUTE):
            raise Exception("ERROR: Receiver %s has '%s', which is for stream receivers" % (destination, model.CXX_STREAM_SENDERS_ATTRIBUTE))
        for message in messages:
            for parameter in message.parameters:
                if parameter.name in ('connection', 'destinationID', 'sendResult', 'reply'):
                    raise Exception("ERROR: Message %s.%s has a parameter named '%s', which its C++ sender ('%s') uses itself" % (destination, message.name, parameter.name, model.CXX_STREAM_SENDERS_ATTRIBUTE))
            for parameter in message.reply_parameters or []:
                if parameter.name == 'succeeded':
                    raise Exception("ERROR: Message %s.%s has a reply parameter named 'succeeded', which its C++ sender's result ('%s') has itself" % (destination, message.name, model.CXX_STREAM_SENDERS_ATTRIBUTE))
                # The result outlives the reply's buffer.
                if model.has_cxx_stream_sender(message) and model.has_non_owning_type(parameter):
                    raise Exception("ERROR: Message %s.%s has a reply parameter '%s' of type '%s', which does not own its storage, so its C++ sender's result ('%s') can't hold it" % (destination, message.name, parameter.name, parameter.type, model.CXX_STREAM_SENDERS_ATTRIBUTE))
        receiver.cxx_stream_senders_destination = cxx_stream_senders_destination
    if not messages_from:
        receiver.enforce_swift_types_constraints()
    return receiver


# A message that a receiver with 'MessagesFrom=' takes by name from that receiver, with attributes of its own.
class MessageReference(object):
    def __init__(self, name, attributes, condition):
        self.name = name
        self.attributes = frozenset(attributes or [])
        self.condition = condition


def resolve_swift_sends(receivers):
    """Finds the receivers that each receiver with 'SwiftSends=' names, whose messages its Swift sends."""
    receivers_by_name = {receiver.name: receiver for receiver in receivers}
    for receiver in receivers:
        if not receiver.swift_sends_names:
            continue
        if not (receiver.swift_receiver or receiver.swift_receiver_build_enabled_by or receiver.is_swift_implementation()):
            raise Exception("ERROR: Receiver %s has 'SwiftSends=', which is for Swift receivers and receivers implemented in Swift" % receiver.name)
        receiver.swift_sends = []
        for name in receiver.swift_sends_names:
            destination = receivers_by_name.get(name)
            if not destination:
                raise Exception("ERROR: Receiver %s has 'SwiftSends=%s', which is not one of the receivers generated with it" % (receiver.name, name))
            receiver.swift_sends.append(destination)


def resolve_message_references(receivers):
    """Replaces each message that a receiver with 'MessagesFrom=' names with copies of that receiver's definitions of it."""
    receivers_by_name = {receiver.name: receiver for receiver in receivers}
    for receiver in receivers:
        if not receiver.messages_from:
            continue
        source = receivers_by_name.get(receiver.messages_from)
        if not source:
            raise Exception("ERROR: Receiver %s has 'MessagesFrom=%s', which is not one of the receivers generated with it" % (receiver.name, receiver.messages_from))
        if source.messages_from:
            raise Exception("ERROR: Receiver %s has 'MessagesFrom=%s', which takes its own messages from %s" % (receiver.name, source.name, source.messages_from))
        messages = []
        for message in receiver.messages:
            if not isinstance(message, MessageReference):
                messages.append(message)
                continue
            definitions = [definition for definition in source.messages if definition.name == message.name]
            if not definitions:
                raise Exception("ERROR: Receiver %s takes message %s from %s, which has no such message" % (receiver.name, message.name, source.name))
            for definition in definitions:
                condition = combine_condition([condition for condition in (message.condition, definition.condition) if condition])
                parameters = [copy.copy(parameter) for parameter in definition.parameters]
                reply_parameters = [copy.copy(parameter) for parameter in definition.reply_parameters] if definition.reply_parameters is not None else None
                for parameter in parameters + (reply_parameters or []):
                    parameter.condition = condition
                messages.append(model.Message(definition.name, parameters, reply_parameters, definition.attributes | message.attributes, condition,
                                              definition.validator, definition.enabled_by, definition.enabled_by_exception, definition.enabled_by_conjunction,
                                              definition.coalescing_key_indices))
        receiver.messages = messages
        receiver.enforce_swift_types_constraints()


def parse_attributes_string(attributes_string):
    if not attributes_string:
        return None
    return attributes_string.split()


def split_parameters_string(parameters_string):
    parameters = []
    current_parameter_string = ''

    nest_level = 0
    for character in parameters_string:
        if character == ',' and nest_level == 0:
            parameters.append(current_parameter_string)
            current_parameter_string = ''
            continue

        if character == '<':
            nest_level += 1
        elif character == '>':
            nest_level -= 1

        current_parameter_string += character

    parameters.append(current_parameter_string)
    return parameters


def parse_parameters_string(parameters_string):
    parameters = []

    for parameter_string in split_parameters_string(parameters_string):
        match = re.search(r'\s*(?:\[(?P<attributes>.*?)\]\s+)?(?P<type_and_name>.*)', parameter_string)
        attributes_string, type_and_name_string = match.group('attributes', 'type_and_name')

        split = type_and_name_string.rsplit(' ', 1)
        parameter_kind = 'class'
        if split[0].startswith('struct '):
            parameter_kind = 'struct'
            split[0] = split[0][7:]
        elif split[0].startswith('enum:'):
            parameter_kind = split[0][:split[0].find(' ')]
            split[0] = split[0][split[0].find(' ') + 1:]

        if len(split) != 2:
            raise Exception("ERROR: Argument '%s' in parameter list '%s' is missing either type or name" % (type_and_name_string, parameter_string))

        parameter_type = split[0]
        parameter_name = split[1]

        parameters.append(model.Parameter(kind=parameter_kind, type=parameter_type, name=parameter_name, attributes=parse_attributes_string(attributes_string)))
    return parameters


def parse_enabled_by_string(enabled_by_string):
    enabled_by = None
    enabled_by_conjunction = None

    has_and_conjunction = '&&' in enabled_by_string
    has_or_conjunction = '||' in enabled_by_string

    if has_and_conjunction and has_or_conjunction:
        raise Exception('ERROR: EnabledBy cannot contain both && and || conjunctions')
    elif has_and_conjunction:
        enabled_by = re.split(r'\s*&&\s*', enabled_by_string)
        enabled_by_conjunction = '&&'
    elif has_or_conjunction:
        enabled_by = re.split(r'\s*\|\|\s*', enabled_by_string)
        enabled_by_conjunction = '||'
    else:
        enabled_by = [enabled_by_string.strip()]
        enabled_by_conjunction = None

    return enabled_by, enabled_by_conjunction


def parse_process_name_string(value):
    names = [name.strip() for name in value.split('|')]
    for name in names:
        if name not in ["UI", "Networking", "GPU", "WebContent", "Model"]:
            raise Exception('ERROR: Invalid Process Name found')
    return '|'.join(names)


def parse_coalescing_keys(coalescing_keys_string, parameter_names):
    coalescing_key_names = [part.strip() for part in coalescing_keys_string.split(',')]
    return [parameter_names.index(name) for name in coalescing_key_names]
