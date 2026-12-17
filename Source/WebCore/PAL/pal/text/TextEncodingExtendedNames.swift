// Copyright (C) 2004-2017 Apple Inc. All rights reserved.
// Copyright (C) 2006 Alexey Proskuryakov <ap@nypop.com>
// Copyright (C) 2007-2009 Torch Mobile, Inc.
// Copyright (C) 2016-2017 Apple Inc. All rights reserved.
// Copyright (C) 2020 Apple Inc. All rights reserved.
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

internal import pal.Core.text.TextCodecBoundaryTypes

// The encoding names that are not registered until a name misses the base names: the replacement encoding, the table of
// ICU's encodings, the Encoding Standard's multi-byte and single-byte encodings.
//
// Generated from the text codecs' registration lists: the names are in registration order, none is a duplicate (compared
// without case), none has a comma or is "8859_1", none is "UTF-7", "BOCU-1" or "SCSU", and the flags are the Japanese and
// backslash sets resolved through the names. TextCodec.TextEncodingRegistryNames in TestWebKitAPI checks all of it.

/// A canonical encoding name, the aliases that resolve to it, the codec that decodes and encodes it, and its flags.
struct TextEncodingExtendedGroup {
    /// Also an alias of itself.
    let name: StaticString
    let aliases: [StaticString]
    let codec: PAL.TextCodecID
    let isJapanese: Bool
    /// Whether the encoding shows a backslash as a currency symbol, for IE compatibility.
    ///
    /// See http://blogs.msdn.com/michkap/archive/2005/09/17/469941.aspx.
    let backslashAsCurrencySymbol: Bool

    init(
        name: StaticString,
        aliases: [StaticString],
        codec: PAL.TextCodecID,
        isJapanese: Bool = false,
        backslashAsCurrencySymbol: Bool = false
    ) {
        self.name = name
        self.aliases = aliases
        self.codec = codec
        self.isJapanese = isJapanese
        self.backslashAsCurrencySymbol = backslashAsCurrencySymbol
    }
}

extension PAL.TextCodecID {
    static func ofKind(_ kind: PAL.TextCodecKind) -> Self {
        Self(kind: kind, singleByte: .ISO_8859_3, cjk: .EUC_JP)
    }

    fileprivate static func singleByteCodec(_ encoding: PAL.TextCodecSingleByteEncoding) -> Self {
        Self(kind: .SingleByte, singleByte: encoding, cjk: .EUC_JP)
    }

    fileprivate static func cjkCodec(_ encoding: PAL.TextCodecCJKEncoding) -> Self {
        Self(kind: .CJK, singleByte: .ISO_8859_3, cjk: encoding)
    }
}

/// The groups in the order they register: replacement, ICU's table, CJK, single-byte.
let textEncodingExtendedGroups: [TextEncodingExtendedGroup] = [
    TextEncodingExtendedGroup(
        name: "replacement",
        aliases: [
            "csiso2022kr", "hz-gb-2312", "iso-2022-cn", "iso-2022-cn-ext", "iso-2022-kr",
        ],
        codec: .ofKind(.Replacement)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-2",
        aliases: [
            "csisolatin2", "iso-ir-101", "iso8859-2", "iso88592", "iso_8859-2", "iso_8859-2:1987", "l2", "latin2",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-4",
        aliases: [
            "csisolatin4", "iso-ir-110", "iso8859-4", "iso88594", "iso_8859-4", "iso_8859-4:1988", "l4", "latin4",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-5",
        aliases: [
            "csisolatincyrillic", "cyrillic", "iso-ir-144", "iso8859-5", "iso88595", "iso_8859-5", "iso_8859-5:1988",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-10",
        aliases: [
            "csisolatin6", "iso-ir-157", "iso8859-10", "iso885910", "l6", "latin6", "iso8859101992", "isoir157",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-13",
        aliases: [
            "iso8859-13", "iso885913",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-14",
        aliases: [
            "iso8859-14", "iso885914", "isoceltic", "iso8859141998", "isoir199", "latin8", "l8",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-15",
        aliases: [
            "csisolatin9", "iso8859-15", "iso885915", "iso_8859-15", "l9",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-16",
        aliases: [
            "isoir226", "iso8859162001", "l10", "latin10",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "KOI8-R",
        aliases: [
            "cskoi8r", "koi", "koi8", "koi8_r",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "macintosh",
        aliases: [
            "csmacintosh", "mac", "x-mac-roman", "macroman", "x-macroman",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1250",
        aliases: [
            "cp1250", "x-cp1250", "winlatin2",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1251",
        aliases: [
            "cp1251", "wincyrillic", "x-cp1251",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1254",
        aliases: [
            "winturkish", "cp1254", "csisolatin5", "iso-8859-9", "iso-ir-148", "iso8859-9", "iso88599", "iso_8859-9", "iso_8859-9:1989",
            "l5", "latin5", "x-cp1254",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1256",
        aliases: [
            "winarabic", "cp1256", "x-cp1256",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1258",
        aliases: [
            "winvietnamese", "cp1258", "x-cp1258",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "x-mac-cyrillic",
        aliases: [
            "maccyrillic", "x-mac-ukrainian", "windows-10007", "mac-cyrillic", "maccy", "x-MacCyrillic", "x-MacUkraine",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "x-mac-greek",
        aliases: [
            "windows-10006", "macgr", "x-MacGreek",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "x-mac-centraleurroman",
        aliases: [
            "windows-10029", "x-mac-ce", "macce", "maccentraleurope", "x-MacCentralEurope",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "x-mac-turkish",
        aliases: [
            "windows-10081", "mactr", "x-MacTurkish",
        ],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "EUC-TW",
        aliases: [],
        codec: .ofKind(.ICU)
    ),
    TextEncodingExtendedGroup(
        name: "Big5",
        aliases: [
            "big5-hkscs", "cn-big5", "csbig5", "x-x-big5",
        ],
        codec: .cjkCodec(.Big5)
    ),
    TextEncodingExtendedGroup(
        name: "EUC-JP",
        aliases: [
            "cseucpkdfmtjapanese", "x-euc-jp",
        ],
        codec: .cjkCodec(.EUC_JP),
        isJapanese: true,
        backslashAsCurrencySymbol: true
    ),
    TextEncodingExtendedGroup(
        name: "Shift_JIS",
        aliases: [
            "csshiftjis", "ms932", "ms_kanji", "shift-jis", "sjis", "windows-31j", "x-sjis",
        ],
        codec: .cjkCodec(.Shift_JIS),
        isJapanese: true,
        backslashAsCurrencySymbol: true
    ),
    TextEncodingExtendedGroup(
        name: "EUC-KR",
        aliases: [
            "cseuckr", "csksc56011987", "iso-ir-149", "korean", "ks_c_5601-1987", "ks_c_5601-1989", "ksc5601", "ksc_5601", "windows-949",
            "x-windows-949", "x-uhc",
        ],
        codec: .cjkCodec(.EUC_KR)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-2022-JP",
        aliases: ["csiso2022jp"],
        codec: .cjkCodec(.ISO2022JP),
        isJapanese: true,
        backslashAsCurrencySymbol: true
    ),
    TextEncodingExtendedGroup(
        name: "GBK",
        aliases: [
            "chinese", "csgb2312", "csiso58gb231280", "gb2312", "gb_2312", "gb_2312-80", "iso-ir-58", "x-gbk", "cn-gb", "csgb231280",
            "x-euc-cn", "euc-cn", "cp936", "ms936", "gb2312-1980", "windows-936", "windows-936-2000",
        ],
        codec: .cjkCodec(.GBK)
    ),
    TextEncodingExtendedGroup(
        name: "gb18030",
        aliases: [
            "ibm-1392", "windows-54936",
        ],
        codec: .cjkCodec(.GB18030)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-3",
        aliases: [
            "csisolatin3", "iso-ir-109", "iso8859-3", "iso88593", "iso_8859-3", "iso_8859-3:1988", "l3", "latin3",
        ],
        codec: .singleByteCodec(.ISO_8859_3)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-6",
        aliases: [
            "arabic", "asmo-708", "csiso88596e", "csiso88596i", "csisolatinarabic", "ecma-114", "iso-8859-6-e", "iso-8859-6-i",
            "iso-ir-127", "iso8859-6", "iso88596", "iso_8859-6", "iso_8859-6:1987",
        ],
        codec: .singleByteCodec(.ISO_8859_6)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-7",
        aliases: [
            "csisolatingreek", "ecma-118", "elot_928", "greek", "greek8", "iso-ir-126", "iso8859-7", "iso88597", "iso_8859-7",
            "iso_8859-7:1987", "sun_eu_greek",
        ],
        codec: .singleByteCodec(.ISO_8859_7)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-8",
        aliases: [
            "csiso88598e", "csisolatinhebrew", "hebrew", "iso-8859-8-e", "iso-ir-138", "iso8859-8", "iso88598", "iso_8859-8",
            "iso_8859-8:1988", "visual",
        ],
        codec: .singleByteCodec(.ISO_8859_8)
    ),
    TextEncodingExtendedGroup(
        name: "ISO-8859-8-I",
        aliases: [
            "csiso88598i", "logical",
        ],
        codec: .singleByteCodec(.ISO_8859_8)
    ),
    TextEncodingExtendedGroup(
        name: "windows-874",
        aliases: [
            "dos-874", "iso-8859-11", "iso8859-11", "iso885911", "tis-620",
        ],
        codec: .singleByteCodec(.Windows_874)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1253",
        aliases: [
            "cp1253", "x-cp1253",
        ],
        codec: .singleByteCodec(.Windows_1253)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1255",
        aliases: [
            "cp1255", "x-cp1255",
        ],
        codec: .singleByteCodec(.Windows_1255)
    ),
    TextEncodingExtendedGroup(
        name: "windows-1257",
        aliases: [
            "cp1257", "x-cp1257",
        ],
        codec: .singleByteCodec(.Windows_1257)
    ),
    TextEncodingExtendedGroup(
        name: "KOI8-U",
        aliases: ["koi8-ru"],
        codec: .singleByteCodec(.KOI8U)
    ),
    TextEncodingExtendedGroup(
        name: "IBM866",
        aliases: [
            "866", "cp866", "csibm866",
        ],
        codec: .singleByteCodec(.IBM866)
    ),
]
