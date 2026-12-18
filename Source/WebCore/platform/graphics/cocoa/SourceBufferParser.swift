// Copyright (C) 2020 Apple Inc. All rights reserved.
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

// MEDIA_SOURCE is off on Mac Catalyst, watchOS and tvOS.
#if ENABLE_MEDIA_SOURCE

import WebCore_Private.Core.SourceBufferParser
import WebCore_Private.Core.SourceBufferParserAVFObjC
import WebCore_Private.Core.SourceBufferParserWebM

extension WebCore.SourceBufferParser {
    /// How well the WebM or the AVFoundation parser supports `type`: the better of their answers.
    @cxx
    @implementation
    public static func isContentTypeSupported(_ type: WebCore.ContentType) -> WebCore.MediaPlayerEnums.SupportsType {
        let supportsLimitedMatroska = false
        let webMSupport = WebCore.SourceBufferParserWebM.isContentTypeSupported(type, supportsLimitedMatroska)
        if webMSupport == .IsSupported {
            return webMSupport
        }
        let avfObjCSupport = WebCore.SourceBufferParserAVFObjC.isContentTypeSupported(type)
        return webMSupport.rawValue < avfObjCSupport.rawValue ? avfObjCSupport : webMSupport
    }

    /// Sets the callback that runs the parser's client calls on the client's thread.
    @cxx
    @implementation
    public func setCallOnClientThreadCallback(_ callback: WebCore.SourceBufferParser.CallOnClientThreadArgument) {
        let callback = callback.take()
        assert(Bool(fromCxx: callback))
        m_callOnClientThreadCallback = consume callback
    }
}

#endif // ENABLE_MEDIA_SOURCE
