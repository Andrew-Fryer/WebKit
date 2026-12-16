// Copyright (C) 2015-2026 Apple Inc. All rights reserved.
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

#if WTF_PLATFORM_MAC

import AppKit
import OSLog
import WebKit_Internal
internal import WebCore
import wtf
private import pal.spi.cocoa.NSAccessibilitySPI

#if ENABLE_PDF_HUD

private func platformAccessibilityDisplayModeState(
    _ state: WebKit.PDFAccessibilityDisplayModeState
) -> WKPDFHUDViewAccessibilityDisplayModeState {
    switch state {
    case .Ineligible:
        return .unavailable
    case .Off:
        return .inactive
    case .On:
        return .active
    @unknown default:
        assertionFailure("unreachable")
        return .unavailable
    }
}

#endif // ENABLE_PDF_HUD

extension WebKit.WebViewImpl {
    // MARK: - PDF HUDs

    #if ENABLE_PDF_HUD

    @cxx
    @implementation
    func createPDFHUD(
        _ identifier: WebKit.PDFPluginIdentifier,
        _ frameID: WebCore.FrameIdentifier,
        _ boundingBoxInMainFrameView: WebCore.IntRect
    ) {
        removePDFHUD(identifier)

        let actionHandler: @MainActor @Sendable (WKPDFHUDViewControlAction) -> Void = { [weak webView = protectedWebView] action in
            guard let impl = webView?._impl() else {
                return
            }
            let page = impl.protectedPage
            switch action {
            case .zoomIn:
                page.pdfZoomIn(identifier, frameID)
            case .zoomOut:
                page.pdfZoomOut(identifier, frameID)
            case .toggleAccessibilityDisplayMode:
                #if ENABLE_AX_PDF_SUPPORT
                page.pdfToggleAccessibilityDisplayMode(identifier, frameID)
                #endif
                break
            case .openInPreview:
                page.pdfOpenWithPreview(identifier, frameID)
            case .savePDF:
                page.pdfSaveToPDF(identifier, frameID)
            @unknown default:
                break
            }
        }

        let compositingBordersVisible = protectedPage.preferences().compositingBordersVisible()

        let frame = NSRect(
            x: Double(boundingBoxInMainFrameView.x()),
            y: Double(boundingBoxInMainFrameView.y()),
            width: Double(boundingBoxInMainFrameView.width()),
            height: Double(boundingBoxInMainFrameView.height())
        )
        let webView = protectedWebView
        if protectedPage.preferences().useAlternatePDFHUD() {
            let hud = WKAlternatePDFHUDView.make(
                frame: frame,
                frameIdentifier: frameID.toUInt64(),
                compositingBordersVisible: compositingBordersVisible,
                actionHandler: actionHandler
            )
            webView?.addSubview(hud)
            addPDFHUDViewForSwift(identifier, hud)
        } else {
            let hud = WKDefaultPDFHUDView.make(
                frame: frame,
                frameIdentifier: frameID.toUInt64(),
                compositingBordersVisible: compositingBordersVisible,
                actionHandler: actionHandler
            )
            webView?.addSubview(hud)
            addPDFHUDViewForSwift(identifier, hud)
        }
    }

    @cxx
    @implementation
    func updatePDFHUDLocation(_ identifier: WebKit.PDFPluginIdentifier, _ boundingBoxInMainFrameView: WebCore.IntRect) {
        pdfHUDViewForSwift(identifier).get()?.frame = NSRect(
            x: Double(boundingBoxInMainFrameView.x()),
            y: Double(boundingBoxInMainFrameView.y()),
            width: Double(boundingBoxInMainFrameView.width()),
            height: Double(boundingBoxInMainFrameView.height())
        )
    }

    @cxx
    @implementation
    func updatePDFHUDAccessibilityDisplayMode(
        _ identifier: WebKit.PDFPluginIdentifier,
        _ accessibilityDisplayModeState: WebKit.PDFAccessibilityDisplayModeState
    ) {
        let state = platformAccessibilityDisplayModeState(accessibilityDisplayModeState)
        switch pdfHUDViewForSwift(identifier).get() {
        case let hud as WKDefaultPDFHUDView:
            hud.setAccessibilityDisplayModeState(state)
        case let hud as WKAlternatePDFHUDView:
            hud.setAccessibilityDisplayModeState(state)
        default:
            break
        }
    }

    @cxx
    @implementation
    func removePDFHUD(_ identifier: WebKit.PDFPluginIdentifier) {
        takePDFHUDViewForSwift(identifier).get()?.removeFromSuperview()
    }

    @cxx
    @implementation
    func removeAllPDFHUDs() {
        for hud in pdfHUDViews().get() as? [NSView] ?? [] {
            hud.removeFromSuperview()
        }
        clearPDFHUDViewsForSwift()
    }

    @cxx
    @implementation
    func pdfHUDs() -> WebKit.RetainPtrNSSet {
        WebKit.RetainPtrNSSet(Set<AnyHashable>(pdfHUDViews().get() as? [NSView] ?? []))
    }

    @cxx
    @implementation
    func showPDFHUD(_ identifier: WebKit.PDFPluginIdentifier) {
        switch pdfHUDViewForSwift(identifier).get() {
        case let hud as WKDefaultPDFHUDView:
            hud.show()
        case let hud as WKAlternatePDFHUDView:
            hud.show()
        default:
            break
        }
    }

    @cxx
    @implementation
    func hitTestPDFHUD(_ locationInView: WebCore.FloatPoint) -> WebKit.RetainPtrNSView {
        let view = protectedWebView
        let point = NSPoint(x: Double(locationInView.x()), y: Double(locationInView.y()))
        for hud in pdfHUDViews().get() as? [NSView] ?? [] {
            guard let hitView = hud.hitTest(point) else {
                continue
            }
            if hitView === view {
                continue
            }
            if hitView === hud || hitView.isDescendant(of: hud) {
                return WebKit.RetainPtrNSView(hitView)
            }
        }
        return WebKit.RetainPtrNSView(nil)
    }

    @cxx
    @implementation
    func isPointOnPDFHUD(_ locationInView: WebCore.FloatPoint) -> Bool {
        hitTestPDFHUD(locationInView).get() != nil
    }

    #endif // ENABLE_PDF_HUD

    // MARK: - Remote accessibility

    @cxx
    @implementation
    func accessibilitySettingsDidChange() {
        protectedPage.accessibilitySettingsDidChange()
    }

    @cxx
    @implementation
    func setAccessibilityWebProcessToken(_ tokenData: WebKit.RetainPtrNSData, _ pid: pid_t) {
        let data = tokenData.get()
        if pid == protectedPage.legacyMainFrameProcess().processID() {
            if let data, data.count != 0 {
                remoteAccessibilityChild = NSAccessibilityRemoteUIElement(remoteToken: data)
            } else {
                remoteAccessibilityChild = nil
            }
            remoteAccessibilityChildTokenData = data
            updateRemoteAccessibilityRegistration(true)
        }
    }

    @cxx
    @implementation
    func accessibilityRemoteChildTokenHash() -> UInt {
        UInt(bitPattern: (remoteAccessibilityChildTokenData as NSData?)?.hash ?? 0)
    }

    @cxx
    @implementation
    func accessibilityUIProcessLocalTokenHash() -> UInt {
        UInt(bitPattern: (remoteAccessibilityTokenGeneratedByUIProcess as NSData?)?.hash ?? 0)
    }

    @cxx
    @implementation
    func remoteAccessibilityChildToken() -> WebKit.RetainPtrNSData {
        WebKit.RetainPtrNSData(remoteAccessibilityChildTokenData)
    }

    @cxx
    @implementation
    func hasRemoteAccessibilityChild() -> Bool {
        remoteAccessibilityChildIfNotSuspended().get() != nil
    }

    @cxx
    @implementation
    func updateRemoteAccessibilityRegistration(_ registerProcess: Bool) {
        // When the tree is connected/disconnected, the remote accessibility registration
        // needs to be updated with the pid of the remote process. If the process is going
        // away, that information is not present in WebProcess
        var pid: pid_t = 0
        if registerProcess {
            pid = protectedPage.legacyMainFrameProcess().processID()
        } else {
            pid = remoteAccessibilityChild?.processIdentifier() ?? 0
            remoteAccessibilityChild = nil
            remoteAccessibilityChildTokenData = nil
        }
        if pid == 0 {
            return
        }

        if registerProcess {
            NSAccessibilityRemoteUIElement.registerRemoteUIProcessIdentifier(pid)
            addRegisteredRemoteAccessibilityPidForSwift(pid)
        } else {
            NSAccessibilityRemoteUIElement.unregisterRemoteUIProcessIdentifier(pid)
            removeRegisteredRemoteAccessibilityPidForSwift(pid)
        }
    }

    @cxx
    @implementation
    func registeredRemoteAccessibilityPids() -> WebKit.RetainPtrNSArrayOfNSNumber {
        WebKit.RetainPtrNSArrayOfNSNumber(registeredRemoteAccessibilityPIDs.map { NSNumber(value: $0) })
    }

    @cxx
    @implementation
    func accessibilityRegisterUIProcessTokens() {
        // Initialize remote accessibility when the window connection has been established.
        guard let view = protectedWebView else {
            return
        }
        let remoteElementToken = NSAccessibilityRemoteUIElement.remoteToken(forLocalUIElement: view)
        remoteAccessibilityTokenGeneratedByUIProcess = remoteElementToken
        let remoteWindowToken = NSAccessibilityRemoteUIElement.remoteToken(forLocalUIElement: window() as Any)
        registerUIProcessAccessibilityTokensForSwift(
            WebKit.RetainPtrNSData(remoteElementToken),
            WebKit.RetainPtrNSData(remoteWindowToken)
        )
    }

    @cxx
    @implementation
    func accessibilityFocusedUIElement() -> WebKit.RetainPtrId {
        enableAccessibilityIfNecessary(WebKit.RetainPtrNSString(nil))
        return WebKit.RetainPtrId(remoteAccessibilityChildIfNotSuspended().get())
    }

    @cxx
    @implementation
    func accessibilityHitTest(_ point: CGPoint) -> WebKit.RetainPtrId {
        accessibilityFocusedUIElement()
    }

    @cxx
    @implementation
    func enableAccessibilityIfNecessary(_ attributeName: WebKit.RetainPtrNSString) {
        // The attributes NSAccessibilityParentAttribute and NSAccessibilityPositionAttribute do not require AX initialization in the WebContent process.
        let name = attributeName.get() as String?
        if name != NSAccessibility.Attribute.parent.rawValue && name != NSAccessibility.Attribute.position.rawValue {
            #if ENABLE_INITIALIZE_ACCESSIBILITY_ON_DEMAND
            // Bring the accessibility server up before any web process is told accessibility is on.
            initializeAccessibilityIfNecessaryForSwift()
            #endif
            WebKit.WebProcessProxy.setAccessibilityModeForWebContent(.MainThread)
        }

        if didUpdateFramesForAccessibility {
            return
        }
        didUpdateFramesForAccessibility = true

        // Update the window frame on the web process so that the correct accessibility position is
        // transmitted (when AX is off, that position is not calculated).
        updateWindowAndViewFrames()
    }

    private var superviewOfWebView: NSView? {
        unsafe protectedWebView?.superview // Safety: copied out and retained at once
    }

    @cxx
    @implementation
    func accessibilityAttributeValue(
        _ attribute: WebKit.RetainPtrNSString,
        _ parameterObject: WebKit.RetainPtrNSObject
    ) -> WebKit.RetainPtrId {
        enableAccessibilityIfNecessary(attribute)

        let name = attribute.get() as String?
        let parameter: Any? = parameterObject.get()
        if name == NSAccessibility.Attribute.children.rawValue {
            let warningView = accessibilityWarningViewForSwift()
            var child: AnyObject? = warningView.get() as AnyObject?
            if child == nil {
                child = remoteAccessibilityChildIfNotSuspended().get()
                #if ENABLE_WEB_PROCESS_SUSPENSION_DELAY
                if child != nil {
                    protectedPage.takeAccessibilityActivityWhenInWindow()
                }
                #endif
            }

            guard let child else {
                return WebKit.RetainPtrId(nil)
            }
            return WebKit.RetainPtrId([child] as NSArray)
        }
        if name == NSAccessibility.Attribute.role.rawValue {
            return WebKit.RetainPtrId(NSAccessibility.Role.group.rawValue as NSString)
        }
        if name == NSAccessibility.Attribute.roleDescription.rawValue {
            return WebKit.RetainPtrId(NSAccessibility.Role.group.description(with: nil) as NSString?)
        }
        if name == NSAccessibility.Attribute.parent.rawValue {
            let parent = superviewOfWebView
            return WebKit.RetainPtrId(parent.flatMap { NSAccessibility.unignoredAncestor(of: $0) } as AnyObject?)
        }
        if name == NSAccessibility.Attribute.enabled.rawValue {
            return WebKit.RetainPtrId(NSNumber(value: true))
        }

        if name == "AXConvertRelativeFrame" {
            if let value = parameter as? NSValue {
                return WebKit.RetainPtrId(NSValue(rect: rootViewToScreenForSwift(value.rectValue)))
            }
        }

        return WebKit.RetainPtrId(protectedWebView?._web_superAccessibilityAttributeValue(name))
    }

    @cxx
    @implementation
    func remoteAccessibilityChildIfNotSuspended() -> WebKit.RetainPtrNSAccessibilityRemoteUIElement {
        if legacyMainFrameProcessIsSuspendedForSwift() {
            return WebKit.RetainPtrNSAccessibilityRemoteUIElement(nil)
        }
        return WebKit.RetainPtrNSAccessibilityRemoteUIElement(remoteAccessibilityChild)
    }

    // MARK: - Image analysis

    #if ENABLE_IMAGE_ANALYSIS

    @cxx
    @implementation
    func processImageAnalyzerRequest(
        _ requestObject: WebKit.RetainPtrVKCImageAnalyzerRequest,
        _ completion: WebKit.ImageAnalyzerRequestReply
    ) -> Int32 {
        guard let analyzer = ensureImageAnalyzerForSwift().get(), let request = requestObject.get() else {
            return 0
        }
        return analyzer.processRequest(
            request,
            progressHandler: nil,
            completionHandler: WebKit.WebViewImpl.makeImageAnalyzerRequestCompletionBlockForSwift(completion)
        )
    }

    @cxx
    @implementation
    func imageAnalysisOverlayViewHasCursorAtPoint(_ locationInView: NSPoint) -> Bool {
        imageAnalysisOverlayViewObject?.interactableItemExists(at: locationInView) ?? false
    }

    @cxx
    @implementation
    func cancelTextRecognitionForVideoInElementFullscreen() {
        let identifier = currentImageAnalysisRequestID
        currentImageAnalysisRequestID = 0
        if identifier != 0 {
            imageAnalyzerForSwift().get()?.cancelRequestID(Int32(bitPattern: identifier))
        }
        uninstallImageAnalysisOverlayView()
    }

    @cxx
    @implementation
    func installImageAnalysisOverlayView(_ analysisObject: WebKit.RetainPtrVKCImageAnalysis) {
        let analysis = analysisObject.get()
        performOrDeferImageAnalysisOverlayViewHierarchyTask { [weak webView = protectedWebView] in
            guard let webView, let impl = webView._impl() else {
                return
            }

            if case .none = impl.imageAnalysisOverlayViewObject {
                impl.imageAnalysisOverlayViewObject = WebKit.WebViewImpl.makeImageAnalysisOverlayViewForSwift(webView.bounds).get()
                impl.setUpImageAnalysisOverlayViewDelegateForSwift()
                WebKit.prepareImageAnalysisForOverlayView(impl.imageAnalysisOverlayViewObject)
                let bounds = impl.imageAnalysisInteractionBoundsStorage
                let releaseLog = WebKit.LogChannel.ImageAnalysis().releaseLog
                releaseLog.log(
                    "Installing image analysis overlay view at {{ \(Double(bounds.x()), format: .fixed(precision: 0)), \(Double(bounds.y()), format: .fixed(precision: 0)) }, { \(Double(bounds.width()), format: .fixed(precision: 0)), \(Double(bounds.height()), format: .fixed(precision: 0)) }}"
                )
            }

            guard let overlayView = impl.imageAnalysisOverlayViewObject else {
                return
            }
            overlayView.analysis = analysis
            webView.addSubview(overlayView)
        }
    }

    @cxx
    @implementation
    func uninstallImageAnalysisOverlayView() {
        performOrDeferImageAnalysisOverlayViewHierarchyTask { [weak webView = protectedWebView] in
            guard let webView, let impl = webView._impl(), let overlayView = impl.imageAnalysisOverlayViewObject else {
                return
            }

            WebKit.LogChannel.ImageAnalysis().releaseLog.log("Uninstalling image analysis overlay view")
            overlayView.removeFromSuperview()
            impl.clearImageAnalysisOverlayViewDelegateForSwift()
            impl.imageAnalysisOverlayViewObject = nil
            impl.imageAnalysisInteractionBoundsStorage = WebCore.FloatRect()
        }
    }

    #endif // ENABLE_IMAGE_ANALYSIS
}

#endif // WTF_PLATFORM_MAC
