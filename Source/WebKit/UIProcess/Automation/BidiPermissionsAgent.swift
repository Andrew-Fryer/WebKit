// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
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

internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
struct BidiPermissionsStorageAccessPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var topFrameDomainValue = WTF.String()
    fileprivate var embeddedDomainValue = WTF.String()
    fileprivate var grantedValue = false
    fileprivate var matchingPagesValue = WebKit.BidiBrowsingContextAgent.PageRefPtrVector()

    @used
    func error() -> WTF.String { errorValue }
    @used
    func topFrameDomain() -> WTF.String { topFrameDomainValue }
    @used
    func embeddedDomain() -> WTF.String { embeddedDomainValue }
    @used
    func granted() -> Bool { grantedValue }
    @used
    func matchingPages() -> WebKit.BidiBrowsingContextAgent.PageRefPtrVector { matchingPagesValue }
}

@_expose(Cxx)
@used
func bidiPermissionsPlanStorageAccess(
    _ descriptor: WTF.JSONImpl.Object,
    _ origin: consuming WTF.String,
    _ state: Inspector.`Protocol`.BidiPermissions.PermissionState,
    _ session: WebKit.WebAutomationSession
) -> BidiPermissionsStorageAccessPlan {
    var plan = BidiPermissionsStorageAccessPlan()
    let permissionName = descriptor.getString(WTF.String(fromUTF8: "name"))
    if permissionName.isNull() {
        plan.errorValue = WTF.String(fromUTF8: "MissingParameter;The parameter 'name' was not found.")
        return plan
    }

    let permissionNameString = permissionName.description
    guard permissionNameString == "storage-access" else {
        plan.errorValue = WTF.String(fromUTF8: "NotImplemented;Permission '\(permissionNameString)' not supported yet.")
        return plan
    }

    let topFrameDomain = WebKit.BidiPermissionsAgentSupport.registrableDomainForURLString(origin)
    let subFrameURLString = descriptor.getString(WTF.String(fromUTF8: "subFrameURL"))
    let embeddedDomain =
        subFrameURLString.description == "*"
        ? topFrameDomain
        : WebKit.BidiPermissionsAgentSupport.registrableDomainForURLString(subFrameURLString)

    let candidatePages = WebKit.BidiBrowsingContextAgent.automationControlledPages(session)
    let topFrameDomainString = topFrameDomain.description
    var matchingPages = WebKit.BidiBrowsingContextAgent.PageRefPtrVector()
    for index in 0..<candidatePages.size() {
        guard let page = candidatePages[index].get() else {
            continue
        }
        let pageDomain = WebKit.BidiPermissionsAgentSupport.registrableDomainForPage(page)
        if pageDomain.description == topFrameDomainString {
            matchingPages.append(consuming: candidatePages[index])
        }
    }

    plan.topFrameDomainValue = topFrameDomain
    plan.embeddedDomainValue = embeddedDomain
    plan.grantedValue = (state == .Granted)
    plan.matchingPagesValue = matchingPages
    return plan
}

#endif
