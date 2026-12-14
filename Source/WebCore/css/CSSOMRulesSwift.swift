// Copyright (C) 2007, 2008, 2012, 2014, 2016, 2021, 2024-2026 Apple Inc. All rights reserved.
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

// FIXME: Remove these imports once Swift C++ operator lookup no longer requires modules referenced by unrelated WebCore headers.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif
internal import wtf.Core.Stopwatch

internal import WebCore_Private.Core.CSSFontPaletteValuesRule
internal import WebCore_Private.Core.CSSKeyframeRule
internal import WebCore_Private.Core.CSSNamespaceRule
internal import WebCore_Private.Core.CSSOMSwiftInterop
internal import WebCore_Private.Core.CSSPositionTryRule
internal import WebCore_Private.Core.CSSRule
internal import WebCore_Private.Core.CSSViewTransitionRule
internal import WebCore_Private.Core.ColorSerialization
internal import WebCore_Private.Core.FontPaletteValues
internal import WebCore_Private.Core.StyleRule

// MARK: - String Helpers

@inline(always)
private func appendASCIIByte(_ builder: inout WTF.StringBuilder, _ byte: UInt8) {
    var character = WTF.Latin1Character()
    character.value = byte
    builder.append(character)
}

@inline(always)
private func appendASCIILiteral(_ builder: inout WTF.StringBuilder, _ literal: Swift.String) {
    for byte in literal.utf8 {
        appendASCIIByte(&builder, byte)
    }
}

private func makeASCIIString(_ literal: Swift.String) -> WTF.String {
    var builder = WTF.StringBuilder()
    appendASCIILiteral(&builder, literal)
    return WebCore.cssomStringOf(&builder)
}

private func stringValue(_ atom: WTF.AtomString) -> WTF.String {
    var copy = atom
    return copy.releaseString()
}

private func appendUnsignedDecimal(_ builder: inout WTF.StringBuilder, _ value: UInt32) {
    if value == 0 {
        appendASCIIByte(&builder, 0x30) // '0'
        return
    }
    var digits = InlineArray<10, UInt8>(repeating: 0)
    var count = 0
    var remaining = value
    while remaining > 0 {
        digits[count] = UInt8(UInt32(0x30) + (remaining % 10))
        remaining /= 10
        count += 1
    }
    var index = count
    while index > 0 {
        index -= 1
        appendASCIIByte(&builder, digits[index])
    }
}

// MARK: - CSSFontPaletteValuesRule

extension WebCore.StyleRuleFontPaletteValues {
    fileprivate func cssomName() -> WTF.String {
        stringValue(self.m_name)
    }

    fileprivate func cssomFontFamily() -> WTF.String {
        let count = self.m_fontFamilies.size()
        if count == 0 {
            return cssomEmptyWTFString()
        }
        var builder = WTF.StringBuilder()
        for index in 0..<count {
            if index > 0 {
                appendASCIILiteral(&builder, ", ")
            }
            builder.append(WebCore.serializeFontFamily(stringValue(self.m_fontFamilies[index])))
        }
        return WebCore.cssomStringOf(&builder)
    }

    fileprivate func cssomBasePalette() -> WTF.String {
        guard let palette = Optional(fromCxx: self.m_basePalette) else {
            return cssomEmptyWTFString()
        }
        switch palette.type {
        case .Light:
            return makeASCIIString("light")
        case .Dark:
            return makeASCIIString("dark")
        case .Integer:
            var builder = WTF.StringBuilder()
            appendUnsignedDecimal(&builder, palette.integer)
            return WebCore.cssomStringOf(&builder)
        @unknown default:
            fatalError()
        }
    }

    fileprivate func cssomOverrideColors() -> WTF.String {
        let count = self.m_overrideColors.size()
        var builder = WTF.StringBuilder()
        for index in 0..<count {
            if index > 0 {
                appendASCIILiteral(&builder, ", ")
            }
            let item = self.m_overrideColors[index]
            appendUnsignedDecimal(&builder, item.first)
            appendASCIIByte(&builder, 0x20) // ' '
            builder.append(WebCore.serializationForCSS(item.second))
        }
        return WebCore.cssomStringOf(&builder)
    }

    fileprivate func cssomCSSText() -> WTF.String {
        var builder = WTF.StringBuilder()

        appendASCIILiteral(&builder, "@font-palette-values ")
        builder.append(cssomSerializeIdentifier(self.cssomName()))
        appendASCIILiteral(&builder, " { ")

        if !self.m_fontFamilies.isEmpty() {
            appendASCIILiteral(&builder, "font-family: ")
            builder.append(self.cssomFontFamily())
            appendASCIILiteral(&builder, "; ")
        }

        if let palette = Optional(fromCxx: self.m_basePalette) {
            switch palette.type {
            case .Light:
                appendASCIILiteral(&builder, "base-palette: light; ")
            case .Dark:
                appendASCIILiteral(&builder, "base-palette: dark; ")
            case .Integer:
                appendASCIILiteral(&builder, "base-palette: ")
                appendUnsignedDecimal(&builder, palette.integer)
                appendASCIILiteral(&builder, "; ")
            @unknown default:
                break
            }
        }

        let overrideCount = self.m_overrideColors.size()
        if overrideCount > 0 {
            appendASCIILiteral(&builder, "override-colors:")
            for index in 0..<overrideCount {
                if index > 0 {
                    appendASCIIByte(&builder, 0x2C) // ','
                }
                let item = self.m_overrideColors[index]
                appendASCIIByte(&builder, 0x20) // ' '
                appendUnsignedDecimal(&builder, item.first)
                appendASCIIByte(&builder, 0x20) // ' '
                builder.append(WebCore.serializationForCSS(item.second))
            }
            appendASCIILiteral(&builder, "; ")
        }

        appendASCIIByte(&builder, 0x7D) // '}'
        return WebCore.cssomStringOf(&builder)
    }
}

extension WebCore.CSSFontPaletteValuesRule {
    @cxx @implementation
    public func name() -> WTF.String {
        self.m_fontPaletteValuesRule.get().cssomName()
    }

    @cxx @implementation
    public func fontFamily() -> WTF.String {
        self.m_fontPaletteValuesRule.get().cssomFontFamily()
    }

    @cxx @implementation
    public func basePalette() -> WTF.String {
        self.m_fontPaletteValuesRule.get().cssomBasePalette()
    }

    @cxx @implementation
    public func overrideColors() -> WTF.String {
        self.m_fontPaletteValuesRule.get().cssomOverrideColors()
    }

    @cxx @implementation
    public override func cssText() -> WTF.String {
        self.m_fontPaletteValuesRule.get().cssomCSSText()
    }
}

// MARK: - CSSPositionTryRule

extension WebCore.StyleRulePositionTry {
    fileprivate func cssomProperties() -> WebCore.StyleProperties {
        self.m_properties.get()
    }
}

extension WebCore.CSSPositionTryRule {
    @cxx @implementation
    public func name() -> WTF.String {
        cssomSerializeIdentifier(stringValue(self.m_positionTryRule.get().name()))
    }

    @cxx @implementation
    public override func cssText() -> WTF.String {
        var builder = WTF.StringBuilder()
        appendASCIILiteral(&builder, "@position-try ")
        builder.append(self.name())
        appendASCIILiteral(&builder, " {")

        let properties = self.m_positionTryRule.get().cssomProperties()
        let defaultContext = WebCore.CSS.SerializationContext()
        let declarations = cssomStylePropertiesAsText(properties, defaultContext)
        if !declarations.isEmpty() {
            appendASCIIByte(&builder, 0x20) // ' '
            builder.append(declarations)
            appendASCIIByte(&builder, 0x20) // ' '
        } else {
            appendASCIIByte(&builder, 0x20) // ' '
        }

        appendASCIIByte(&builder, 0x7D) // '}'
        return WebCore.cssomStringOf(&builder)
    }
}

// MARK: - CSSViewTransitionRule

extension WebCore.StyleRuleViewTransition {
    fileprivate func cssomNavigation() -> WTF.AtomString {
        guard let nav = Optional(fromCxx: self.m_navigation) else {
            return WTF.AtomString(cssomEmptyWTFString())
        }
        if nav == .Auto {
            return WTF.AtomString(makeASCIIString("auto"))
        }
        return WTF.AtomString(makeASCIIString("none"))
    }

    fileprivate func cssomCSSText() -> WTF.String {
        var builder = WTF.StringBuilder()
        appendASCIILiteral(&builder, "@view-transition { ")

        if let nav = Optional(fromCxx: self.m_navigation) {
            appendASCIILiteral(&builder, "navigation: ")
            if nav == .Auto {
                appendASCIILiteral(&builder, "auto")
            } else {
                appendASCIILiteral(&builder, "none")
            }
            appendASCIILiteral(&builder, "; ")
        }

        if self.m_explicitlySetTypes {
            appendASCIILiteral(&builder, "types:")
            let count = self.m_types.size()
            if count > 0 {
                for index in 0..<count {
                    appendASCIIByte(&builder, 0x20) // ' '
                    builder.append(cssomSerializeIdentifier(stringValue(self.m_types[index])))
                }
            } else {
                appendASCIILiteral(&builder, " none")
            }
            appendASCIILiteral(&builder, "; ")
        }

        appendASCIIByte(&builder, 0x7D) // '}'
        return WebCore.cssomStringOf(&builder)
    }
}

extension WebCore.CSSViewTransitionRule {
    @cxx @implementation
    public func navigation() -> WTF.AtomString {
        self.m_viewTransitionRule.get().cssomNavigation()
    }

    @cxx @implementation
    public override func cssText() -> WTF.String {
        self.m_viewTransitionRule.get().cssomCSSText()
    }
}

// MARK: - CSSNamespaceRule

extension WebCore.CSSNamespaceRule {
    @cxx @implementation
    public func namespaceURI() -> WTF.AtomString {
        self.m_namespaceRule.get().uri()
    }

    @cxx @implementation
    public func prefix() -> WTF.AtomString {
        self.m_namespaceRule.get().prefix()
    }

    @cxx @implementation
    public override func cssText() -> WTF.String {
        let prefix = stringValue(self.prefix())
        var builder = WTF.StringBuilder()
        appendASCIILiteral(&builder, "@namespace ")
        builder.append(cssomSerializeIdentifier(prefix))
        if !prefix.isEmpty() {
            appendASCIIByte(&builder, 0x20) // ' '
        }
        appendASCIILiteral(&builder, "url(")
        builder.append(cssomSerializeString(stringValue(self.namespaceURI())))
        appendASCIILiteral(&builder, ");")
        return WebCore.cssomStringOf(&builder)
    }
}

// MARK: - StyleRuleKeyframe

extension WebCore.StyleRuleKeyframe {
    @cxx @implementation
    public func keyText() -> WTF.String {
        var builder = WTF.StringBuilder()
        let count = self.m_keys.size()
        for index in 0..<count {
            if index > 0 {
                appendASCIIByte(&builder, 0x2C) // ','
            }
            let key = self.m_keys[index]
            key.writeToString(&builder)
        }
        return WebCore.cssomStringOf(&builder)
    }

    @cxx @implementation
    public func cssText() -> WTF.String {
        var builder = WTF.StringBuilder()
        builder.append(self.keyText())
        let defaultContext = WebCore.CSS.SerializationContext()
        let declarations = cssomStylePropertiesAsText(
            self.m_properties.get(),
            defaultContext
        )
        if !declarations.isEmpty() {
            appendASCIILiteral(&builder, " { ")
            builder.append(declarations)
            appendASCIILiteral(&builder, " }")
        } else {
            appendASCIILiteral(&builder, " { }")
        }
        return WebCore.cssomStringOf(&builder)
    }
}
