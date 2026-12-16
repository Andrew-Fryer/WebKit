// Copyright (C) 2024-2025 Apple Inc. All rights reserved.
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

// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation, NoLeadingUnderscores, AlwaysUseLowerCamelCase

#if ENABLE_WRITING_TOOLS && WTF_PLATFORM_MAC

import AppKit
import Foundation
import WebKit_Internal
import WebCore_Private
import wtf
private import CxxStdlib

@objc
@implementation
extension WKTextAnimationManager {
    private struct EffectData {
        let effectID: UUID?
        let type: WebCore.TextAnimationType
    }

    @nonobjc
    private weak var webView: WKWebView?

    @nonobjc
    private var chunkToEffect: [UUID: EffectData] = [:]

    @nonobjc
    private var effectView: _WTTextEffectView?

    init(webView: WKWebView) {
        self.webView = webView
        super.init()

        let effectView = WebKit.createTextEffectView(self)
        self.effectView = effectView.get()
        self.effectView?.clipsToBounds = true
        self.effectView?.frame = webView.bounds
    }

    @objc(addTextAnimationForAnimationID:style:runMode:unanimatedRangeID:)
    func addTextAnimation(
        forAnimationID uuid: UUID,
        style: WebCore.TextAnimationType,
        runMode: WebCore.TextAnimationRunMode,
        unanimatedRangeID: UUID?
    ) {
        guard let webView, let page = Self.page(of: webView) else {
            return
        }

        if style == .Initial && page.writingToolsTextReplacementsFinished() {
            // When the session has finished sending all of the partial replacements, the `TextAnimationController` may still
            // request an initial text animation for the remaining "unreplaced" range of the context range (which may or may
            // not actually end up getting replaced for a given partial replacement). However, this "unreplaced" range will
            // never end up ever getting replaced if the replacement is finished.
            return
        }

        guard let effectView else {
            return
        }

        let createdEffect = WebKit.createTextEffect(style, uuid, effectView)
        guard let effect = createdEffect.get() else {
            assertionFailure("No text effect was made for the animation's style")
            return
        }

        switch style {
        case .Initial:
            break

        case .Source:
            effect.preCompletion = { [weak webView] in
                let animationID = Self.animationID(from: uuid)
                if let webView, let page = Self.page(of: webView), let animationID {
                    page.callCompletionHandlerForAnimationID(animationID, runMode)
                }
            }

            effect.completion = { [weak self] in
                guard let self else {
                    return
                }

                self.removeTextAnimation(forAnimationID: uuid)

                if !self.hasActiveTextAnimationType() {
                    self.hideTextAnimationView()
                }
            }

        case .Final:
            let remainingID = unanimatedRangeID.flatMap { Self.animationID(from: $0) }

            effect.preCompletion = { [weak webView] in
                guard let remainingID else {
                    return
                }

                if let webView, let page = Self.page(of: webView) {
                    page.updateUnderlyingTextVisibilityForTextAnimationID(
                        remainingID,
                        false,
                        consuming: .init(isolation: nil) { @Sendable in }
                    )
                }
            }

            effect.completion = { [weak self, weak webView, weak effect] in
                effect?.completion = nil

                let page = webView.flatMap { Self.page(of: $0) }
                let animationID = Self.animationID(from: uuid)

                guard let self else {
                    return
                }

                self.removeTextAnimation(forAnimationID: uuid)

                if !self.hasActiveTextAnimationType() {
                    self.hideTextAnimationView()
                }

                guard let page, let animationID else {
                    return
                }

                page.didEndPartialIntelligenceTextAnimationImpl()

                if let remainingID {
                    page.updateUnderlyingTextVisibilityForTextAnimationID(
                        remainingID,
                        true,
                        consuming: .init(isolation: nil) { @Sendable in }
                    )
                }
                page.callCompletionHandlerForAnimationID(animationID, runMode)
            }

        @unknown default:
            break
        }

        if style == .Initial {
            effectView.frame = webView.bounds
        }

        if !effectView.isDescendant(of: webView) {
            webView.addSubview(effectView)
        }

        if !effectView.isDescendant(of: webView) {
            webView.addSubview(effectView)
        }

        let effectID = effectView.add(effect)
        chunkToEffect[uuid] = EffectData(effectID: effectID, type: style)
    }

    @objc(removeTextAnimationForAnimationID:)
    func removeTextAnimation(forAnimationID uuid: UUID) {
        guard let effectData = chunkToEffect[uuid] else {
            return
        }

        _ = effectView?.removeEffect(effectData.effectID)
        chunkToEffect[uuid] = nil
    }

    func hideTextAnimationView() {
        effectView?.removeFromSuperview()
    }

    func hasActiveTextAnimationType() -> Bool {
        !chunkToEffect.isEmpty
    }

    func suppressTextAnimationType() {
        for (chunkID, effectData) in chunkToEffect {
            _ = effectView?.removeEffect(effectData.effectID)

            if effectData.type != .Initial {
                chunkToEffect[chunkID] = nil
            }
        }
    }

    func restoreTextAnimationType() {
        for (chunkID, effectData) in chunkToEffect where effectData.type == .Initial {
            addTextAnimation(forAnimationID: chunkID, style: .Initial, runMode: .RunAnimation, unanimatedRangeID: nil)
        }
    }
}

// MARK: _WTTextPreviewAsyncSource

@objc(WTTextPreviewAsyncSource)
@implementation
extension WKTextAnimationManager {
    @objc(textPreviewsForChunk:completion:)
    func textPreviews(for chunk: _WTTextChunk, completion: (([Any]?) -> Void)?) {
        guard let uuid = Self.animationID(from: chunk) else {
            completion?(nil)
            return
        }

        guard let webView, let page = Self.page(of: webView) else {
            completion?(nil)
            return
        }

        WebKit.getTextPreviewsForTextAnimation(page, uuid) { previews in
            withExtendedLifetime(self) {
                completion?(previews)
            }
        }
    }

    @objc(textPreviewForRect:completion:)
    func textPreview(for rect: CGRect, completion: ((_WTTextPreview?) -> Void)?) {
        guard let webView, let page = Self.page(of: webView) else {
            completion?(nil)
            return
        }

        WebKit.getTextPreviewForRect(page, rect) { preview in
            completion?(preview)
        }
    }

    @objc(updateIsTextVisible:forChunk:completion:)
    func updateIsTextVisible(_ isTextVisible: Bool, for chunk: _WTTextChunk, completion: (() -> Void)?) {
        guard let uuid = Self.animationID(from: chunk) else {
            completion?()
            return
        }

        guard let webView, let page = Self.page(of: webView) else {
            completion?()
            return
        }

        page.updateUnderlyingTextVisibilityForTextAnimationID(
            uuid,
            isTextVisible,
            consuming: .init {
                completion?()
            }
        )
    }
}

extension WKTextAnimationManager {
    fileprivate static func page(of webView: WKWebView) -> WebKit.WebPageProxy? {
        let protectedPage = webView._protectedPage()
        return protectedPage.get()
    }

    fileprivate static func animationID(from uuid: UUID) -> WTF.UUID? {
        Optional(fromCxx: WTF.UUID.fromNSUUID(uuid))
    }

    fileprivate static func animationID(from chunk: _WTTextChunk) -> WTF.UUID? {
        guard let identifier = chunk.identifier, let parsedUUID = UUID(uuidString: identifier) else {
            return nil
        }

        guard let uuid = Optional(fromCxx: WTF.UUID.fromNSUUID(parsedUUID)), uuid.isValid() else {
            return nil
        }

        return uuid
    }
}

// Reflection would read main-actor state from any thread.
extension WKTextAnimationManager: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // ENABLE_WRITING_TOOLS && WTF_PLATFORM_MAC
