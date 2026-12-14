// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
// Copyright (C) 2025 Microsoft Corporation. All rights reserved.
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

private let maxSafeInteger = 9_007_199_254_740_991.0

private func jsonArrayBase(_ array: WTF.JSONImpl.Array) -> WTF.JSONImpl.ArrayBase {
    array
}

private func isSafeInteger(_ value: Double) -> Bool {
    value.isFinite && value.rounded(.towardZero) == value && abs(value) <= maxSafeInteger
}

private func isIntegralDouble(_ value: Double) -> Bool {
    value.isFinite && value.rounded(.down) == value
}

private func parseReadinessStrategy(
    _ optionalWait: WTF.String
) -> Inspector.`Protocol`.Automation.PageLoadStrategy? {
    // `wait` is modeled as an optional string so we can reject invalid provided values (e.g. "" per WPT).
    if optionalWait.isNull() {
        return .None
    }

    switch optionalWait.description {
    case "none":
        return .None
    case "interactive":
        return .Eager
    case "complete":
        return .Normal
    default:
        return nil
    }
}

private func parseNonNegativeInt32(_ object: WTF.JSONImpl.Object, key: Swift.String) -> Int32? {
    guard let value = object.getValue(WTF.String(fromUTF8: key)).get() else {
        return nil
    }

    var number = 0.0
    guard value.asDouble(&number), isIntegralDouble(number), number >= 0, number <= Double(Int32.max) else {
        return nil
    }

    return Int32(number)
}

private func readSerializationDepth(
    _ serializationOptions: WTF.JSONImpl.Object,
    key: Swift.String,
    depth: inout Double?
) -> WTF.String {
    guard let value = serializationOptions.getValue(WTF.String(fromUTF8: key)).get() else {
        return WTF.String()
    }

    if value.isNull() {
        depth = nil
        return WTF.String()
    }

    var number = 0.0
    if !value.asDouble(&number) || !number.isFinite {
        return WTF.String(fromUTF8: "InvalidParameter;serializationOptions.\(key) must be a non-negative integer or null")
    }

    depth = number
    return WTF.String()
}

private func validateCaptureScreenshotFormat(_ format: WTF.JSONImpl.Object) -> WTF.String {
    // https://w3c.github.io/webdriver-bidi/#cddl-type-browsingcontextimageformat
    guard let formatType = format.getValue(WTF.String(fromUTF8: "type")).get() else {
        return WTF.String(fromUTF8: "MissingParameter")
    }

    var formatTypeString = WTF.String()
    _ = formatType.asString(&formatTypeString)
    if formatTypeString.isNull() {
        return WTF.String(fromUTF8: "InvalidParameter")
    }

    if let quality = format.getValue(WTF.String(fromUTF8: "quality")).get() {
        var qualityValue = 0.0
        if !quality.asDouble(&qualityValue) || qualityValue < 0 || qualityValue > 1 {
            return WTF.String(fromUTF8: "InvalidParameter")
        }
    }

    // FIXME: honor the requested image format and quality; captures are always encoded as PNG. <https://webkit.org/b/323422>
    return WTF.String()
}

private func validateCaptureScreenshotImageSize(_ imageSize: WTF.JSONImpl.Object) -> WTF.String {
    // https://w3c.github.io/webdriver-bidi/#cddl-type-browsingcontextimagesize
    for key in ["maxWidth", "maxHeight"] {
        guard let value = imageSize.getValue(WTF.String(fromUTF8: key)).get() else {
            continue
        }

        // maxWidth and maxHeight are js-uint (0..2^53-1) constrained to be greater than 1.
        var doubleValue = 0.0
        if !value.asDouble(&doubleValue) || !isIntegralDouble(doubleValue) || doubleValue <= 1 || doubleValue > maxSafeInteger {
            return WTF.String(fromUTF8: "InvalidParameter")
        }
    }

    // FIXME: honor the requested image size; the captured image is never downscaled. <https://webkit.org/b/323419>
    return WTF.String()
}

private func validateCaptureScreenshotClip(_ clip: WTF.JSONImpl.Object) -> WTF.String {
    // https://w3c.github.io/webdriver-bidi/#cddl-type-browsingcontextcliprectangle
    guard let clipTypeValue = clip.getValue(WTF.String(fromUTF8: "type")).get() else {
        return WTF.String(fromUTF8: "MissingParameter")
    }

    var clipType = WTF.String()
    _ = clipTypeValue.asString(&clipType)
    switch clipType.description {
    case "element":
        guard let elementValue = clip.getValue(WTF.String(fromUTF8: "element")).get() else {
            return WTF.String(fromUTF8: "MissingParameter")
        }
        guard let element = elementValue.asObject().get() else {
            return WTF.String(fromUTF8: "InvalidParameter")
        }
        guard let sharedIDValue = element.getValue(WTF.String(fromUTF8: "sharedId")).get() else {
            return WTF.String(fromUTF8: "MissingParameter")
        }

        var sharedID = WTF.String()
        _ = sharedIDValue.asString(&sharedID)
        if sharedID.isNull() {
            return WTF.String(fromUTF8: "InvalidParameter")
        }

        // `handle` is an optional script.Handle (a string) on a script.SharedReference; reject
        // a malformed one as `invalid argument` before the deferred node-resolution result.
        // https://w3c.github.io/webdriver-bidi/#cddl-type-scriptsharedreference
        if let handleValue = element.getValue(WTF.String(fromUTF8: "handle")).get() {
            var handle = WTF.String()
            _ = handleValue.asString(&handle)
            if handle.isNull() {
                return WTF.String(fromUTF8: "InvalidParameter")
            }
        }

        // FIXME: resolve shared references once the BiDi script module supports node serialization.
        // Until then, no shared reference can name a known node. <https://webkit.org/b/323423>
        return WTF.String(fromUTF8: "NodeNotFound")

    case "box":
        var width = 0.0
        var height = 0.0
        for key in ["x", "y", "width", "height"] {
            guard let value = clip.getValue(WTF.String(fromUTF8: key)).get() else {
                return WTF.String(fromUTF8: "MissingParameter")
            }
            var number = 0.0
            if !value.asDouble(&number) {
                return WTF.String(fromUTF8: "InvalidParameter")
            }
            if key == "width" {
                width = number
            } else if key == "height" {
                height = number
            }
        }

        // A zero-area clip rectangle cannot intersect the origin rectangle. Negative
        // width or height is valid input: the spec's "normalize rect" step flips it to a
        // positive extent, so only an exactly-zero dimension is rejected here.
        // https://w3c.github.io/webdriver-bidi/#normalize-rect
        if width == 0 || height == 0 {
            return WTF.String(fromUTF8: "ScreenshotError")
        }

        // FIXME: apply the clip rectangle to the captured image. <https://webkit.org/b/323419>
        return WTF.String()

    default:
        return WTF.String(fromUTF8: "InvalidParameter")
    }
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateActivate(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String
) -> WTF.String {
    guard let session else {
        return WTF.String(fromUTF8: "InternalError")
    }

    guard session.webPageProxyForHandle(browsingContext).get() != nil else {
        return WTF.String(fromUTF8: "WindowNotFound")
    }

    // FIXME: detect non-top level browsing contexts, returning `invalid argument`.
    return WTF.String()
}

@_expose(Cxx)
struct BidiHandlesPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var pageHandleValue = WTF.String()
    fileprivate var frameHandleValue = WTF.String()

    @used
    func error() -> WTF.String { errorValue }
    @used
    func pageHandle() -> WTF.String { pageHandleValue }
    @used
    func frameHandle() -> WTF.String { frameHandleValue }
}

@_expose(Cxx)
struct BidiCreatePlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var presentationValue: Inspector.`Protocol`.Automation.BrowsingContextPresentation = .Tab

    @used
    func error() -> WTF.String { errorValue }
    @used
    func presentation() -> Inspector.`Protocol`.Automation.BrowsingContextPresentation { presentationValue }
}

@_expose(Cxx)
struct BidiGetTreePlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var hasMaxDepthValue = false
    fileprivate var maxDepthValue: UInt64 = 0
    fileprivate var isChildRootValue = false
    fileprivate var childPageHandleValue = WTF.String()
    fileprivate var childFrameHandleValue = WTF.String()
    fileprivate var pagesToProcessValue = WebKit.BidiBrowsingContextAgent.PageRefPtrVector()

    @used
    func error() -> WTF.String { errorValue }
    @used
    func hasMaxDepth() -> Bool { hasMaxDepthValue }
    @used
    func maxDepth() -> UInt64 { maxDepthValue }
    @used
    func isChildRoot() -> Bool { isChildRootValue }
    @used
    func childPageHandle() -> WTF.String { childPageHandleValue }
    @used
    func childFrameHandle() -> WTF.String { childFrameHandleValue }
    @used
    func pagesToProcess() -> WebKit.BidiBrowsingContextAgent.PageRefPtrVector { pagesToProcessValue }
}

@_expose(Cxx)
struct BidiHandleUserPromptPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var pageHandleValue = WTF.String()
    fileprivate var shouldAcceptValue = true
    fileprivate var promptTextValue = WTF.String()

    @used
    func error() -> WTF.String { errorValue }
    @used
    func pageHandle() -> WTF.String { pageHandleValue }
    @used
    func shouldAccept() -> Bool { shouldAcceptValue }
    @used
    func promptText() -> WTF.String { promptTextValue }
}

@_expose(Cxx)
struct BidiLocateNodesPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var topLevelContextHandleValue = WTF.String()
    fileprivate var frameHandleValue = WTF.String()
    fileprivate var locatorJSONValue = WTF.String()
    fileprivate var hasStartNodesValue = false
    fileprivate var startNodeIdentifiersValue = WebKit.BidiBrowsingContextAgent.StringVector()
    fileprivate var hasMaxNodeCountValue = false
    fileprivate var maxNodeCountValue: UInt64 = 0
    fileprivate var hasMaxObjectDepthValue = false
    fileprivate var maxObjectDepthValue = 0.0
    fileprivate var hasMaxDomDepthValue = false
    fileprivate var maxDomDepthValue = 0.0
    fileprivate var includeShadowTreeValue = WTF.String()
    fileprivate var childFrameHandleForContextLocatorValue = WTF.String()

    @used
    func error() -> WTF.String { errorValue }
    @used
    func topLevelContextHandle() -> WTF.String { topLevelContextHandleValue }
    @used
    func frameHandle() -> WTF.String { frameHandleValue }
    @used
    func locatorJSON() -> WTF.String { locatorJSONValue }
    @used
    func hasStartNodes() -> Bool { hasStartNodesValue }
    @used
    func startNodeIdentifiers() -> WebKit.BidiBrowsingContextAgent.StringVector { startNodeIdentifiersValue }
    @used
    func hasMaxNodeCount() -> Bool { hasMaxNodeCountValue }
    @used
    func maxNodeCount() -> UInt64 { maxNodeCountValue }
    @used
    func hasMaxObjectDepth() -> Bool { hasMaxObjectDepthValue }
    @used
    func maxObjectDepth() -> Double { maxObjectDepthValue }
    @used
    func hasMaxDomDepth() -> Bool { hasMaxDomDepthValue }
    @used
    func maxDomDepth() -> Double { maxDomDepthValue }
    @used
    func includeShadowTree() -> WTF.String { includeShadowTreeValue }
    @used
    func childFrameHandleForContextLocator() -> WTF.String { childFrameHandleForContextLocatorValue }
}

@_expose(Cxx)
struct BidiLocatedNodesParsePlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var sharedIDs: [WTF.String] = []
    fileprivate var values: [WTF.JSONImpl.Value?] = []

    @used
    func error() -> WTF.String { errorValue }
    @used
    func count() -> Int { sharedIDs.count }
    @used
    func sharedID(_ index: Int) -> WTF.String { sharedIDs[index] }
    @used
    func value(_ index: Int) -> WTF.JSONImpl.Value? { values[index] }
}

@_expose(Cxx)
struct BidiNavigatePlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var pageHandleValue = WTF.String()
    fileprivate var frameHandleValue = WTF.String()
    fileprivate var pageLoadStrategyValue: Inspector.`Protocol`.Automation.PageLoadStrategy = .None

    @used
    func error() -> WTF.String { errorValue }
    @used
    func pageHandle() -> WTF.String { pageHandleValue }
    @used
    func frameHandle() -> WTF.String { frameHandleValue }
    @used
    func pageLoadStrategy() -> Inspector.`Protocol`.Automation.PageLoadStrategy { pageLoadStrategyValue }
}

@_expose(Cxx)
struct BidiTraverseHistoryPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var pageHandleValue = WTF.String()
    fileprivate var deltaValue: Int32 = 0

    @used
    func error() -> WTF.String { errorValue }
    @used
    func pageHandle() -> WTF.String { pageHandleValue }
    @used
    func delta() -> Int32 { deltaValue }
}

@_expose(Cxx)
struct BidiSetViewportPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var hasViewportValue = false
    fileprivate var viewportWidthValue: Int32 = 0
    fileprivate var viewportHeightValue: Int32 = 0

    @used
    func error() -> WTF.String { errorValue }
    @used
    func hasViewport() -> Bool { hasViewportValue }
    @used
    func viewportWidth() -> Int32 { viewportWidthValue }
    @used
    func viewportHeight() -> Int32 { viewportHeightValue }
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateCaptureScreenshot(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String,
    _ optionalOrigin: consuming WTF.String,
    _ optionalFormat: WTF.JSONImpl.Object?,
    _ optionalClip: WTF.JSONImpl.Object?,
    _ optionalImageSize: WTF.JSONImpl.Object?
) -> BidiHandlesPlan {
    var plan = BidiHandlesPlan()
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-captureScreenshot
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    // The "get a navigable" algorithm uses `no such frame` for both top-level and child contexts.
    // https://w3c.github.io/webdriver-bidi/#get-a-navigable
    if browsingContext.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.pageHandleValue,
        &plan.frameHandleValue,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    // FIXME: implement the `document` origin; captures are always relative to the viewport. <https://webkit.org/b/323419>
    if !optionalOrigin.isNull() {
        let origin = optionalOrigin.description
        if origin != "viewport" && origin != "document" {
            plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
            return plan
        }
    }

    if let optionalFormat {
        let error = validateCaptureScreenshotFormat(optionalFormat)
        if !error.isEmpty() {
            plan.errorValue = error
            return plan
        }
    }

    if let optionalImageSize {
        let error = validateCaptureScreenshotImageSize(optionalImageSize)
        if !error.isEmpty() {
            plan.errorValue = error
            return plan
        }
    }

    if let optionalClip {
        let error = validateCaptureScreenshotClip(optionalClip)
        if !error.isEmpty() {
            plan.errorValue = error
            return plan
        }
    }

    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateClose(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String
) -> BidiHandlesPlan {
    var plan = BidiHandlesPlan()
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    // FIXME: implement `promptUnload` option.
    if browsingContext.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    var frameHandle = WTF.String()
    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.pageHandleValue,
        &frameHandle,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    if !frameHandle.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    guard session.webPageProxyForHandle(plan.pageHandleValue).get() != nil else {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateCreate(
    _ session: WebKit.WebAutomationSession?,
    _ createType: Inspector.`Protocol`.BidiBrowsingContext.CreateType,
    _ optionalUserContext: consuming WTF.String
) -> BidiCreatePlan {
    var plan = BidiCreatePlan()
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    if !optionalUserContext.isNull() && !session.isValidUserContext(optionalUserContext) {
        plan.errorValue = WTF.String(fromUTF8: "NoSuchUserContext")
        return plan
    }

    // FIXME: implement `referenceContext` option.
    // FIXME: implement `background` option.
    // FIXME: implement `userContext` option (use validated context to create in specific user context).
    switch createType {
    case .Tab:
        plan.presentationValue = .Tab
    case .Window:
        plan.presentationValue = .Window
    @unknown default:
        plan.presentationValue = .Tab
    }

    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateGetTree(
    _ session: WebKit.WebAutomationSession?,
    _ optionalRoot: consuming WTF.String,
    _ hasOptionalMaxDepth: Bool,
    _ optionalMaxDepth: Double
) -> BidiGetTreePlan {
    var plan = BidiGetTreePlan()
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-getTree
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    if hasOptionalMaxDepth {
        if optionalMaxDepth < 0 || !isIntegralDouble(optionalMaxDepth) || optionalMaxDepth > maxSafeInteger {
            plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
            return plan
        }
        plan.hasMaxDepthValue = true
        plan.maxDepthValue = UInt64(optionalMaxDepth)
    }

    // A child frame as the root: the tree is that frame's subtree within its page.
    if !optionalRoot.isEmpty() && session.webPageProxyForHandle(optionalRoot).get() == nil {
        var pageHandle = WTF.String()
        var frameHandle = WTF.String()
        var errorProtocolString = WTF.String()
        if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
            session,
            optionalRoot,
            &pageHandle,
            &frameHandle,
            &errorProtocolString
        ) {
            plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
            return plan
        }

        plan.isChildRootValue = true
        plan.childPageHandleValue = pageHandle
        plan.childFrameHandleValue = frameHandle
        return plan
    }

    let candidatePages = WebKit.BidiBrowsingContextAgent.automationControlledPages(session)
    let hasRoot = !optionalRoot.isEmpty()
    let rootString = optionalRoot.description
    var matchedIndices: [Int] = []
    for index in 0..<candidatePages.size() {
        guard let page = candidatePages[index].get() else {
            continue
        }

        if hasRoot {
            if session.handleForWebPageProxy(page).description == rootString {
                matchedIndices.append(index)
                break
            }
        } else {
            matchedIndices.append(index)
        }
    }

    if hasRoot && matchedIndices.isEmpty {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    // Reverse order so getNextTree can takeLast() in original order.
    var reversedPages = WebKit.BidiBrowsingContextAgent.PageRefPtrVector()
    for index in matchedIndices.reversed() {
        reversedPages.append(consuming: candidatePages[index])
    }
    plan.pagesToProcessValue = reversedPages
    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateHandleUserPrompt(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String,
    _ hasShouldAccept: Bool,
    _ optionalShouldAccept: Bool,
    _ optionalUserText: consuming WTF.String
) -> BidiHandleUserPromptPlan {
    var plan = BidiHandleUserPromptPlan()
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-handleUserPrompt
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    if browsingContext.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    // User prompts belong to the top-level traversable, so a child context handles its page's prompt.
    var frameHandle = WTF.String()
    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.pageHandleValue,
        &frameHandle,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    plan.shouldAcceptValue = hasShouldAccept ? optionalShouldAccept : true
    // A prompt is answered with userText, or the empty string when it is omitted, not with the dialog's default
    // text. userText only applies to prompt dialogs, so ignore the error that other dialog types report.
    // Accepting still fails with no such alert when no dialog is showing.
    plan.promptTextValue = optionalUserText.isNull() ? WTF.String(fromUTF8: "") : optionalUserText
    return plan
}

private func validateLocateNodesSerializationOptions(
    _ serializationOptions: WTF.JSONImpl.Object,
    maxDomDepth: inout Double?,
    maxObjectDepth: inout Double?,
    includeShadowTree: inout WTF.String
) -> WTF.String {
    let maxDomDepthKey = WTF.String(fromUTF8: "maxDomDepth")
    let maxObjectDepthKey = WTF.String(fromUTF8: "maxObjectDepth")
    let includeShadowTreeKey = WTF.String(fromUTF8: "includeShadowTree")

    let validationError = bidiProcessorValidateSerializationOptions(
        serializationOptions.getValue(maxDomDepthKey).get(),
        serializationOptions.getValue(maxObjectDepthKey).get(),
        serializationOptions.getValue(includeShadowTreeKey).get()
    )
    if !validationError.isEmpty() {
        return WTF.String(fromUTF8: "InvalidParameter;\(validationError.description)")
    }

    let domDepthError = readSerializationDepth(serializationOptions, key: "maxDomDepth", depth: &maxDomDepth)
    if !domDepthError.isEmpty() {
        return domDepthError
    }

    let objectDepthError = readSerializationDepth(serializationOptions, key: "maxObjectDepth", depth: &maxObjectDepth)
    if !objectDepthError.isEmpty() {
        return objectDepthError
    }

    if let includeShadowTreeValue = serializationOptions.getValue(includeShadowTreeKey).get() {
        var includeShadowTreeString = WTF.String()
        if !includeShadowTreeValue.asString(&includeShadowTreeString) {
            return WTF.String(fromUTF8: "InvalidParameter")
        }

        let value = includeShadowTreeString.description
        if value != "none" && value != "open" && value != "all" {
            return WTF.String(fromUTF8: "InvalidParameter")
        }
        includeShadowTree = includeShadowTreeString
    }

    return WTF.String()
}

private func validateLocateNodesLocator(
    _ locator: WTF.JSONImpl.Object,
    locatorType: Swift.String,
    locatorValue: WTF.JSONImpl.Value,
    childContextForContextLocator: inout WTF.String
) -> WTF.String {
    if locatorType.isEmpty {
        return WTF.String(fromUTF8: "InvalidParameter;Locator type cannot be empty")
    }

    switch locatorType {
    case "css", "xpath", "innerText":
        var selector = WTF.String()
        if !locatorValue.asString(&selector) {
            return WTF.String(fromUTF8: "InvalidParameter;\(locatorType) locator value must be a string")
        }
        if selector.isEmpty() {
            return WTF.String(fromUTF8: "InvalidSelector;\(locatorType) locator value must not be empty")
        }

    case "accessibility":
        // https://w3c.github.io/webdriver-bidi/#type-browsingContext-Locator
        guard let selector = locatorValue.asObject().get() else {
            return WTF.String(fromUTF8: "InvalidParameter;accessibility locator value must be an object")
        }

        var hasAccessibilityAttribute = false
        for key in ["role", "name"] {
            guard let attributeValue = selector.getValue(WTF.String(fromUTF8: key)).get() else {
                continue
            }
            if attributeValue.type() != .String {
                return WTF.String(fromUTF8: "InvalidParameter;accessibility locator \(key) must be a string")
            }
            hasAccessibilityAttribute = true
        }
        if !hasAccessibilityAttribute {
            return WTF.String(fromUTF8: "InvalidSelector;accessibility locator must have a role or a name")
        }

    case "context":
        guard let selector = locatorValue.asObject().get() else {
            return WTF.String(fromUTF8: "InvalidParameter;context locator value must be an object")
        }
        guard let childContextValue = selector.getValue(WTF.String(fromUTF8: "context")).get(),
            childContextValue.asString(&childContextForContextLocator)
        else {
            return WTF.String(fromUTF8: "InvalidParameter;context locator context must be a string")
        }

    default:
        return WTF.String(fromUTF8: "InvalidParameter;Invalid locator type: '\(locatorType)'")
    }

    if locatorType == "innerText" {
        if let ignoreCase = locator.getValue(WTF.String(fromUTF8: "ignoreCase")).get(), ignoreCase.type() != .Boolean {
            return WTF.String(fromUTF8: "InvalidParameter;innerText locator ignoreCase must be a boolean")
        }

        if let matchType = locator.getValue(WTF.String(fromUTF8: "matchType")).get() {
            var matchTypeString = WTF.String()
            if !matchType.asString(&matchTypeString)
                || (matchTypeString.description != "full" && matchTypeString.description != "partial")
            {
                return WTF.String(fromUTF8: "InvalidParameter;innerText locator matchType must be \"full\" or \"partial\"")
            }
        }

        if let maxDepth = locator.getValue(WTF.String(fromUTF8: "maxDepth")).get() {
            var maxDepthNumber = 0.0
            if !maxDepth.asDouble(&maxDepthNumber) || maxDepthNumber < 0 || !isIntegralDouble(maxDepthNumber)
                || maxDepthNumber > maxSafeInteger
            {
                return WTF.String(fromUTF8: "InvalidParameter;innerText locator maxDepth must be a non-negative integer")
            }
        }
    }

    return WTF.String()
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateLocateNodes(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String,
    _ locator: WTF.JSONImpl.Object,
    _ hasOptionalMaxNodeCount: Bool,
    _ optionalMaxNodeCount: Double,
    _ optionalSerializationOptions: WTF.JSONImpl.Object?,
    _ optionalStartNodes: WTF.JSONImpl.Array?
) -> BidiLocateNodesPlan {
    var plan = BidiLocateNodesPlan()
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-locateNodes
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    guard let locatorTypeValue = locator.getValue(WTF.String(fromUTF8: "type")).get() else {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }
    var locatorType = WTF.String()
    if !locatorTypeValue.asString(&locatorType) {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    guard let locatorValue = locator.getValue(WTF.String(fromUTF8: "value")).get() else {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    if hasOptionalMaxNodeCount {
        if optionalMaxNodeCount <= 0 || !isIntegralDouble(optionalMaxNodeCount) || optionalMaxNodeCount > maxSafeInteger {
            plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
            return plan
        }
        plan.hasMaxNodeCountValue = true
        plan.maxNodeCountValue = UInt64(optionalMaxNodeCount)
    }

    // SerializationOptions defaults: DOM depth 0, object depth unlimited, and no shadow tree children.
    var maxObjectDepth: Double?
    var maxDomDepth: Double? = 0
    var includeShadowTree = WTF.String(fromUTF8: "none")
    if let optionalSerializationOptions {
        let error = validateLocateNodesSerializationOptions(
            optionalSerializationOptions,
            maxDomDepth: &maxDomDepth,
            maxObjectDepth: &maxObjectDepth,
            includeShadowTree: &includeShadowTree
        )
        if !error.isEmpty() {
            plan.errorValue = error
            return plan
        }
    }

    // https://w3c.github.io/webdriver-bidi/#type-script-SharedReference
    if let optionalStartNodes {
        let startNodesBase = jsonArrayBase(optionalStartNodes)
        if startNodesBase.length() == 0 {
            plan.errorValue = WTF.String(fromUTF8: "InvalidParameter;startNodes must not be empty")
            return plan
        }

        var identifiers = WebKit.BidiBrowsingContextAgent.StringVector()
        for index in 0..<startNodesBase.length() {
            let startNode = startNodesBase.get(index).ptr().asObject().get()
            let sharedID = startNode?.getString(WTF.String(fromUTF8: "sharedId")) ?? WTF.String()
            if sharedID.isNull() {
                plan.errorValue = WTF.String(fromUTF8: "InvalidParameter;Each item of startNodes must be a shared reference to a node")
                return plan
            }
            identifiers.append(consuming: sharedID)
        }
        plan.hasStartNodesValue = true
        plan.startNodeIdentifiersValue = identifiers
    }

    let locatorTypeString = locatorType.description
    var childContextForContextLocator = WTF.String()
    let locatorError = validateLocateNodesLocator(
        locator,
        locatorType: locatorTypeString,
        locatorValue: locatorValue,
        childContextForContextLocator: &childContextForContextLocator
    )
    if !locatorError.isEmpty() {
        plan.errorValue = locatorError
        return plan
    }

    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.topLevelContextHandleValue,
        &plan.frameHandleValue,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    // The context locator finds the container element of a child navigable. The web process that has the
    // browsing context's document also has the element, so resolve the child to its frame here. With
    // startNodes the command fails once the web process has checked them, so the child isn't looked at.
    if locatorTypeString == "context" && !plan.hasStartNodesValue {
        // https://w3c.github.io/webdriver-bidi/#get-a-navigable: no navigable has an empty id, so it is "no such frame".
        if childContextForContextLocator.isEmpty() {
            plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
            return plan
        }

        var childPageHandle = WTF.String()
        var childFrameHandle = WTF.String()
        var childError = WTF.String()
        if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
            session,
            childContextForContextLocator,
            &childPageHandle,
            &childFrameHandle,
            &childError
        ) {
            plan.errorValue = childError
            return plan
        }

        plan.childFrameHandleForContextLocatorValue = childFrameHandle
    }

    plan.locatorJSONValue = locator.toJSONString()
    plan.hasMaxObjectDepthValue = maxObjectDepth != nil
    plan.maxObjectDepthValue = maxObjectDepth ?? 0
    plan.hasMaxDomDepthValue = maxDomDepth != nil
    plan.maxDomDepthValue = maxDomDepth ?? 0
    plan.includeShadowTreeValue = includeShadowTree
    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextParseLocateNodesResult(_ resultString: consuming WTF.String) -> BidiLocatedNodesParsePlan {
    var plan = BidiLocatedNodesParsePlan()
    guard let parsedValue = WTF.JSONImpl.Value.parseJSONString(resultString).get(),
        let resultObject = parsedValue.asObject().get()
    else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError;Malformed browsingContext.locateNodes result")
        return plan
    }

    let errorName = resultObject.getString(WTF.String(fromUTF8: "error"))
    if !errorName.isNull() {
        // The web process names these errors after ErrorMessage values. Page script can interfere with the injected
        // script, so only the errors locateNodes can report are passed on, and anything else is an unknown error.
        let details = resultObject.getString(WTF.String(fromUTF8: "message")).description
        let errorNameString = errorName.description
        if errorNameString == "InvalidParameter" || errorNameString == "InvalidSelector" || errorNameString == "NodeNotFound" {
            plan.errorValue = WTF.String(fromUTF8: "\(errorNameString);\(details)")
        } else {
            plan.errorValue = WTF.String(fromUTF8: "InternalError;\(details)")
        }
        return plan
    }

    guard let serializedNodes = resultObject.getArray(WTF.String(fromUTF8: "nodes")).get() else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError;Malformed browsingContext.locateNodes result")
        return plan
    }

    let nodesBase = jsonArrayBase(serializedNodes)
    let typeKey = WTF.String(fromUTF8: "type")
    let sharedIDKey = WTF.String(fromUTF8: "sharedId")
    let valueKey = WTF.String(fromUTF8: "value")

    for index in 0..<nodesBase.length() {
        guard let serializedNode = nodesBase.get(index).ptr().asObject().get(),
            serializedNode.getString(typeKey).description == "node"
        else {
            plan.errorValue = WTF.String(fromUTF8: "InternalError;Malformed browsingContext.locateNodes result")
            return plan
        }

        plan.sharedIDs.append(serializedNode.getString(sharedIDKey))
        plan.values.append(serializedNode.getValue(valueKey).get())
    }

    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateNavigate(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String,
    _ url: consuming WTF.String,
    _ optionalWait: consuming WTF.String
) -> BidiNavigatePlan {
    var plan = BidiNavigatePlan()
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    // https://w3c.github.io/webdriver-bidi/#get-a-navigable: no navigable has an empty id, so it is "no such frame".
    if browsingContext.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.pageHandleValue,
        &plan.frameHandleValue,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    guard let strategy = parseReadinessStrategy(optionalWait) else {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    plan.pageLoadStrategyValue = strategy
    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateReload(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String,
    _ optionalWait: consuming WTF.String
) -> BidiNavigatePlan {
    var plan = BidiNavigatePlan()
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-reload
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    // https://w3c.github.io/webdriver-bidi/#get-a-navigable: no navigable has an empty id, so it is "no such frame".
    if browsingContext.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.pageHandleValue,
        &plan.frameHandleValue,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    guard let strategy = parseReadinessStrategy(optionalWait) else {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    plan.pageLoadStrategyValue = strategy
    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateTraverseHistory(
    _ session: WebKit.WebAutomationSession?,
    _ browsingContext: consuming WTF.String,
    _ delta: Double
) -> BidiTraverseHistoryPlan {
    var plan = BidiTraverseHistoryPlan()
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-traverseHistory
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    // The delta is a js-int: an integer within the safe integer range.
    if !isSafeInteger(delta) {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter;delta must be an integer")
        return plan
    }

    // The "get a navigable" algorithm uses `no such frame` for both top-level and child contexts.
    // https://w3c.github.io/webdriver-bidi/#get-a-navigable
    if browsingContext.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
        return plan
    }

    var frameHandle = WTF.String()
    var errorProtocolString = WTF.String()
    if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
        session,
        browsingContext,
        &plan.pageHandleValue,
        &frameHandle,
        &errorProtocolString
    ) {
        plan.errorValue = errorProtocolString
        return plan
    }

    // Only a top-level traversable has a session history to traverse.
    if !frameHandle.isEmpty() {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter;The browsing context is not a top-level browsing context")
        return plan
    }

    // A safe integer can be as large as 2^53 - 1, beyond the range of int, so this guards the cast below.
    // No session history is anywhere near that long, so such a delta cannot name an entry.
    if abs(delta) > Double(Int32.max) {
        plan.errorValue = WTF.String(fromUTF8: "NoSuchHistoryEntry")
        return plan
    }

    plan.deltaValue = Int32(delta)
    return plan
}

@_expose(Cxx)
@used
func bidiBrowsingContextValidateSetViewport(
    _ session: WebKit.WebAutomationSession?,
    _ optionalContext: consuming WTF.String,
    _ optionalViewport: WTF.JSONImpl.Object?,
    _ hasDevicePixelRatio: Bool,
    _ devicePixelRatio: Double,
    _ optionalUserContexts: WTF.JSONImpl.Array?
) -> BidiSetViewportPlan {
    var plan = BidiSetViewportPlan()
    guard let session else {
        plan.errorValue = WTF.String(fromUTF8: "InternalError")
        return plan
    }

    let hasContext = !optionalContext.isEmpty()
    let hasUserContexts = optionalUserContexts.map { jsonArrayBase($0).length() > 0 } ?? false

    if hasContext == hasUserContexts {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    if let optionalViewport {
        guard let width = parseNonNegativeInt32(optionalViewport, key: "width"),
            let height = parseNonNegativeInt32(optionalViewport, key: "height")
        else {
            plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
            return plan
        }
        plan.hasViewportValue = true
        plan.viewportWidthValue = width
        plan.viewportHeightValue = height
    }

    if hasDevicePixelRatio && devicePixelRatio <= 0 {
        plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
        return plan
    }

    if hasContext {
        guard let page = session.webPageProxyForHandle(optionalContext).get() else {
            plan.errorValue = WTF.String(fromUTF8: "FrameNotFound")
            return plan
        }
        guard let mainFrame = page.mainFrame(),
            session.effectiveHandleForWebFrameProxy(mainFrame).description == optionalContext.description
        else {
            plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
            return plan
        }
        return plan
    }

    if let optionalUserContexts {
        let userContextsBase = jsonArrayBase(optionalUserContexts)
        for index in 0..<userContextsBase.length() {
            var userContext = WTF.String()
            _ = userContextsBase.get(index).ptr().asString(&userContext)
            if userContext.isEmpty() {
                plan.errorValue = WTF.String(fromUTF8: "InvalidParameter")
                return plan
            }
        }
    }

    // FIXME: Support applying the viewport to user contexts.
    // https://bugs.webkit.org/show_bug.cgi?id=288104
    plan.errorValue = WTF.String(fromUTF8: "NotImplemented")
    return plan
}

#endif
