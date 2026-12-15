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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLFormControlElement
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.RenderBlock
internal import WebCore_Private.Core.RenderButton

extension WebCore.RenderButton {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func canBeSelectionLeaf() -> Bool {
        formControlElement().hasEditableStyle()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func hasLineIfEmpty() -> Bool {
        WebCore.dynamicDowncastHTMLInputElement(formControlElement()) != nil
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func updateFromElement() {
        // If we're an input element, we may need to change our button text.
        if let input = WebCore.dynamicDowncastHTMLInputElement(formControlElement()) {
            setText(input.valueWithDefault())
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func canHaveGeneratedChildren() -> Bool {
        // Input elements can't have generated children, but button elements can. We'll
        // write the code assuming any other button types that might emerge in the future
        // can also have children.
        WebCore.dynamicDowncastHTMLInputElement(formControlElement()) == nil
    }

    // Only clip overflow on input elements, to match other browsers.
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func hasControlClip() -> Bool {
        WebCore.dynamicDowncastHTMLInputElement(formControlElement()) != nil
    }
}
