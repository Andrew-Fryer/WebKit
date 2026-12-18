//
// Copyright (C) 2021-2023 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1.  Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS'' AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS BE LIABLE FOR
// ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//

import WebKit_Internal
import WebCore_Private
#if hasFeature(Embedded)
import _Concurrency
internal import WebCore
#endif

extension SwiftDispatch.TestWithSwiftImplementation {
    @cxx
    @implementation
    static func dispatchSendString(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder
    ) -> Bool {
        var decoder = decoder
        let url: String?
        do {
            url = try IPCCoding.WTFString.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            _ = Task.immediateOnMainActor {
                await SendStringInvocation(
                    target: target,
                    connection: connection,
                    url: url
                )
                .run()
            }
        }
        return true
    }

    private final class SendStringInvocation {
        private let target: WebKit.TestWithSwiftImplementation
        private let connection: IPC.Connection
        private let url: String?

        init(
            target: WebKit.TestWithSwiftImplementation,
            connection: IPC.Connection,
            url: String?
        ) {
            self.target = target
            self.connection = connection
            self.url = url
        }

        @MainActor
        func run() async {
            do {
                try await mayThrowInvalidMessage(
                    target.sendString(
                        connection: connection,
                        url: url
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
    }

    @cxx
    @implementation
    static func dispatchSendStringAsync(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder,
        _ replyEncoder: sending IPC.SwiftReplyEncoder
    ) -> Bool {
        var decoder = decoder
        let url: String?
        do {
            url = try IPCCoding.WTFString.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            _ = Task.immediateOnMainActor {
                await SendStringAsyncInvocation(
                    target: target,
                    connection: connection,
                    url: url,
                    replyEncoder: replyEncoder
                )
                .run()
            }
        }
        return true
    }

    private final class SendStringAsyncInvocation {
        private let target: WebKit.TestWithSwiftImplementation
        private let connection: IPC.Connection
        private let url: String?
        private let replyEncoder: IPC.SwiftReplyEncoder

        init(
            target: WebKit.TestWithSwiftImplementation,
            connection: IPC.Connection,
            url: String?,
            replyEncoder: IPC.SwiftReplyEncoder
        ) {
            self.target = target
            self.connection = connection
            self.url = url
            self.replyEncoder = replyEncoder
        }

        @MainActor
        func run() async {
            do {
                let reply = try await mayThrowInvalidMessage(
                    target.sendStringAsync(
                        connection: connection,
                        url: url
                    )
                )
                IPCCoding.WTFString.encode(reply, to: replyEncoder)
                replyEncoder.send()
            } catch {
                markMessageInvalid(error, on: connection)
                replyEncoder.cancel()
            }
        }
    }

    @cxx
    @implementation
    static func dispatchSendStringSync(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder,
        _ replyEncoder: sending IPC.SwiftReplyEncoder
    ) -> Bool {
        var decoder = decoder
        let url: String?
        do {
            url = try IPCCoding.WTFString.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            _ = Task.immediateOnMainActor {
                await SendStringSyncInvocation(
                    target: target,
                    connection: connection,
                    url: url,
                    replyEncoder: replyEncoder
                )
                .run()
            }
        }
        return true
    }

    private final class SendStringSyncInvocation {
        private let target: WebKit.TestWithSwiftImplementation
        private let connection: IPC.Connection
        private let url: String?
        private let replyEncoder: IPC.SwiftReplyEncoder

        init(
            target: WebKit.TestWithSwiftImplementation,
            connection: IPC.Connection,
            url: String?,
            replyEncoder: IPC.SwiftReplyEncoder
        ) {
            self.target = target
            self.connection = connection
            self.url = url
            self.replyEncoder = replyEncoder
        }

        @MainActor
        func run() async {
            do {
                let reply = try await mayThrowInvalidMessage(
                    target.sendStringSync(
                        connection: connection,
                        url: url
                    )
                )
                UInt64.encode(reply, to: replyEncoder)
                replyEncoder.send()
            } catch {
                markMessageInvalid(error, on: connection)
                replyEncoder.cancel()
            }
        }
    }

    @cxx
    @implementation
    static func dispatchSendDirect(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder
    ) -> Bool {
        var decoder = decoder
        let value: UInt32
        do {
            value = try UInt32.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            do throws(InvalidMessage) {
                try mayThrowInvalidMessage(
                    target.sendDirect(
                        connection: connection,
                        value: value
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
        return true
    }

    @cxx
    @implementation
    static func dispatchAsyncReplyValue(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder,
        _ replyEncoder: sending IPC.SwiftReplyEncoder
    ) -> Bool {
        var decoder = decoder
        let value: UInt32
        do {
            value = try UInt32.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            do throws(InvalidMessage) {
                try mayThrowInvalidMessage(
                    target.asyncReplyValue(
                        connection: connection,
                        value: value,
                        reply: TestWithSwiftImplementationAsyncReplyValueReply(replyEncoder: replyEncoder)
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
        return true
    }

    @cxx
    @implementation
    static func dispatchAsyncEmptyReplyValue(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder,
        _ replyEncoder: sending IPC.SwiftReplyEncoder
    ) -> Bool {
        var decoder = decoder
        let value: UInt32
        do {
            value = try UInt32.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            do throws(InvalidMessage) {
                try mayThrowInvalidMessage(
                    target.asyncEmptyReplyValue(
                        connection: connection,
                        value: value,
                        reply: TestWithSwiftImplementationAsyncEmptyReplyValueReply(replyEncoder: replyEncoder)
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
        return true
    }

    @cxx
    @implementation
    static func dispatchSetDomains(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder,
        _ replyEncoder: sending IPC.SwiftReplyEncoder
    ) -> Bool {
        var decoder = decoder
        let domains: IPCTypes.HashSetInWireOrder<IPCTypes.RegistrableDomain>
        do {
            domains = try IPCCoding.HashSet<IPCTypes.CxxName.WebCore_RegistrableDomain>.decode(from: &decoder)
        } catch {
            return false
        }
        MainActor.assumeIsolated {
            do throws(InvalidMessage) {
                try mayThrowInvalidMessage(
                    target.setDomains(
                        connection: connection,
                        domains: domains,
                        reply: TestWithSwiftImplementationSetDomainsReply(replyEncoder: replyEncoder)
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
        return true
    }

    @cxx
    @implementation
    static func dispatchTakeCxxDecodedURL(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder
    ) -> Bool {
        var decoder = decoder
        let url: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedURLUrl
        guard let decodedUrl = CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedURLUrl.decode(&decoder) else {
            return false
        }
        url = decodedUrl
        MainActor.assumeIsolated {
            _ = Task.immediateOnMainActor {
                await TakeCxxDecodedURLInvocation(
                    target: target,
                    connection: connection,
                    url: url
                )
                .run()
            }
        }
        return true
    }

    private final class TakeCxxDecodedURLInvocation {
        private let target: WebKit.TestWithSwiftImplementation
        private let connection: IPC.Connection
        private let url: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedURLUrl

        init(
            target: WebKit.TestWithSwiftImplementation,
            connection: IPC.Connection,
            url: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedURLUrl
        ) {
            self.target = target
            self.connection = connection
            self.url = url
        }

        @MainActor
        func run() async {
            do {
                try await mayThrowInvalidMessage(
                    target.takeCxxDecodedURL(
                        connection: connection,
                        url: url
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    static func dispatchTakeCxxDecodedOnCocoa(
        _ target: sending WebKit.TestWithSwiftImplementation,
        _ connection: sending IPC.Connection,
        _ decoder: IPC.SwiftDecoder,
        _ replyEncoder: sending IPC.SwiftReplyEncoder
    ) -> Bool {
        var decoder = decoder
        let resourceRequest: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaResourceRequest
        let url: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaUrl
        guard
            let decodedResourceRequest = CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaResourceRequest.decode(
                &decoder
            )
        else {
            return false
        }
        resourceRequest = decodedResourceRequest
        guard let decodedUrl = CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaUrl.decode(&decoder) else {
            return false
        }
        url = decodedUrl
        MainActor.assumeIsolated {
            _ = Task.immediateOnMainActor {
                await TakeCxxDecodedOnCocoaInvocation(
                    target: target,
                    connection: connection,
                    resourceRequest: resourceRequest,
                    url: url,
                    replyEncoder: replyEncoder
                )
                .run()
            }
        }
        return true
    }

    private final class TakeCxxDecodedOnCocoaInvocation {
        private let target: WebKit.TestWithSwiftImplementation
        private let connection: IPC.Connection
        private let resourceRequest: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaResourceRequest
        private let url: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaUrl
        private let replyEncoder: IPC.SwiftReplyEncoder

        init(
            target: WebKit.TestWithSwiftImplementation,
            connection: IPC.Connection,
            resourceRequest: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaResourceRequest,
            url: CxxDecodedArguments.TestWithSwiftImplementation.TakeCxxDecodedOnCocoaUrl,
            replyEncoder: IPC.SwiftReplyEncoder
        ) {
            self.target = target
            self.connection = connection
            self.resourceRequest = resourceRequest
            self.url = url
            self.replyEncoder = replyEncoder
        }

        @MainActor
        func run() async {
            do {
                try await mayThrowInvalidMessage(
                    target.takeCxxDecodedOnCocoa(
                        connection: connection,
                        resourceRequest: resourceRequest,
                        url: url,
                        reply: TestWithSwiftImplementationTakeCxxDecodedOnCocoaReply(replyEncoder: replyEncoder)
                    )
                )
            } catch {
                markMessageInvalid(error, on: connection)
            }
        }
    }
    #endif
}

struct TestWithSwiftImplementationAsyncReplyValueReply: ~Copyable {
    private let replyEncoder: IPC.SwiftReplyEncoder

    fileprivate init(replyEncoder: IPC.SwiftReplyEncoder) {
        self.replyEncoder = replyEncoder
    }

    consuming func send(_ reply: Bool) {
        Bool.encode(reply, to: replyEncoder)
        replyEncoder.send()
    }

    // send() as a completion handler, which sends the reply the first time it is called.
    consuming func completionHandler() -> (Bool) -> Void {
        var reply = Optional(self)
        return { reply.take()?.send($0) }
    }

    deinit {
        replyEncoder.endAsyncReply()
    }
}

struct TestWithSwiftImplementationAsyncEmptyReplyValueReply: ~Copyable {
    private let replyEncoder: IPC.SwiftReplyEncoder

    fileprivate init(replyEncoder: IPC.SwiftReplyEncoder) {
        self.replyEncoder = replyEncoder
    }

    consuming func send() {
        replyEncoder.send()
    }

    // send() as a completion handler, which sends the reply the first time it is called.
    consuming func completionHandler() -> () -> Void {
        var reply = Optional(self)
        return { reply.take()?.send() }
    }

    deinit {
        replyEncoder.endAsyncReply()
    }
}

struct TestWithSwiftImplementationSetDomainsReply: ~Copyable {
    private let replyEncoder: IPC.SwiftReplyEncoder

    fileprivate init(replyEncoder: IPC.SwiftReplyEncoder) {
        self.replyEncoder = replyEncoder
    }

    consuming func send() {
        replyEncoder.send()
    }

    // send() as a completion handler, which sends the reply the first time it is called.
    consuming func completionHandler() -> () -> Void {
        var reply = Optional(self)
        return { reply.take()?.send() }
    }

    deinit {
        replyEncoder.endAsyncReply()
    }
}

#if WTF_PLATFORM_COCOA
struct TestWithSwiftImplementationTakeCxxDecodedOnCocoaReply: ~Copyable {
    private let replyEncoder: IPC.SwiftReplyEncoder

    fileprivate init(replyEncoder: IPC.SwiftReplyEncoder) {
        self.replyEncoder = replyEncoder
    }

    // C++ encodes the reply, with the encoder it is given.
    consuming func send(encodedBy encode: (IPC.SwiftReplyEncoder) -> Void) {
        encode(replyEncoder)
        replyEncoder.send()
    }

    deinit {
        replyEncoder.cancel()
    }
}
#endif
