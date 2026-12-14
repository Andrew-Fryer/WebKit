// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_WEBDRIVER_BIDI

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private struct StoredVirtualWalletBehavior {
    let action: Inspector.`Protocol`.BidiDigitalCredentials.VirtualWalletAction
    let presentationProtocol: WebCore.DigitalCredentialPresentationProtocol
    let responseJSON: Swift.String
}

private func presentationProtocol(
    for protocolValue: Inspector.`Protocol`.BidiDigitalCredentials.DigitalCredentialProtocol
) -> WebCore.DigitalCredentialPresentationProtocol {
    switch protocolValue {
    case .OrgIsoMdoc:
        return .OrgIsoMdoc
    case .Openid4vpV1Unsigned:
        return .Openid4vpV1Unsigned
    case .Openid4vpV1Signed:
        return .Openid4vpV1Signed
    case .Openid4vpV1Multisigned:
        return .Openid4vpV1Multisigned
    @unknown default:
        fatalError("Unhandled DigitalCredentialProtocol")
    }
}

@_expose(Cxx)
struct BidiVirtualWalletBehaviorLookup {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var hasBehaviorValue = false
    fileprivate var actionValue: Inspector.`Protocol`.BidiDigitalCredentials.VirtualWalletAction = .Clear
    fileprivate var protocolValue = WebCore.DigitalCredentialPresentationProtocol.OrgIsoMdoc
    fileprivate var responseJSONValue = WTF.String()

    @used
    func hasBehavior() -> Bool { hasBehaviorValue }
    @used
    func action() -> Inspector.`Protocol`.BidiDigitalCredentials.VirtualWalletAction { actionValue }
    @used
    func presentationProtocol() -> WebCore.DigitalCredentialPresentationProtocol { protocolValue }
    @used
    func responseJSON() -> WTF.String { responseJSONValue }
}

@_expose(Cxx)
final class BidiDigitalCredentialsAgentSwiftState {
    private var behaviorsByContext: [Swift.String: StoredVirtualWalletBehavior] = [:]
    private var defaultBehavior: StoredVirtualWalletBehavior?

    @used
    init() {}

    @used
    func setVirtualWalletBehavior(
        _ action: Inspector.`Protocol`.BidiDigitalCredentials.VirtualWalletAction,
        _ optionalContext: consuming WTF.String,
        _ hasProtocol: Bool,
        _ protocolValue: Inspector.`Protocol`.BidiDigitalCredentials.DigitalCredentialProtocol,
        _ optionalResponse: WTF.JSONImpl.Object?
    ) -> WTF.String {
        let contextKey = optionalContext.isEmpty() ? nil : optionalContext.description

        switch action {
        case .Respond:
            guard hasProtocol else {
                return WTF.String(fromUTF8: "InvalidParameter;Action 'respond' requires a 'protocol' parameter.")
            }
            guard let optionalResponse else {
                return WTF.String(fromUTF8: "InvalidParameter;Action 'respond' requires a 'response' parameter.")
            }

            let behavior = StoredVirtualWalletBehavior(
                action: action,
                presentationProtocol: presentationProtocol(for: protocolValue),
                responseJSON: optionalResponse.toJSONString().description
            )
            applyBehavior(behavior, for: contextKey)
        case .Decline, .Wait:
            guard !hasProtocol else {
                return WTF.String(fromUTF8: "InvalidParameter;Only action 'respond' accepts a 'protocol' parameter.")
            }
            guard optionalResponse == nil else {
                return WTF.String(fromUTF8: "InvalidParameter;Only action 'respond' accepts a 'response' parameter.")
            }

            applyBehavior(
                StoredVirtualWalletBehavior(
                    action: action,
                    presentationProtocol: .OrgIsoMdoc,
                    responseJSON: ""
                ),
                for: contextKey
            )
        case .Clear:
            guard !hasProtocol else {
                return WTF.String(fromUTF8: "InvalidParameter;Only action 'respond' accepts a 'protocol' parameter.")
            }
            guard optionalResponse == nil else {
                return WTF.String(fromUTF8: "InvalidParameter;Only action 'respond' accepts a 'response' parameter.")
            }

            if let contextKey {
                behaviorsByContext.removeValue(forKey: contextKey)
            } else {
                defaultBehavior = nil
            }
        @unknown default:
            return WTF.String(fromUTF8: "InvalidParameter")
        }

        return WTF.String()
    }

    private func applyBehavior(_ behavior: StoredVirtualWalletBehavior, for contextKey: Swift.String?) {
        if let contextKey {
            behaviorsByContext[contextKey] = behavior
        } else {
            defaultBehavior = behavior
        }
    }

    @used
    func behaviorForContext(_ browsingContextID: consuming WTF.String) -> BidiVirtualWalletBehaviorLookup {
        guard let behavior = behaviorsByContext[browsingContextID.description] ?? defaultBehavior else {
            return BidiVirtualWalletBehaviorLookup()
        }

        return BidiVirtualWalletBehaviorLookup(
            hasBehaviorValue: true,
            actionValue: behavior.action,
            protocolValue: behavior.presentationProtocol,
            responseJSONValue: behavior.responseJSON.isEmpty ? WTF.String() : WTF.String(fromUTF8: behavior.responseJSON)
        )
    }
}

#endif
