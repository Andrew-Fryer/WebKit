/*
 * Copyright (C) 2010 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef WKType_h
#define WKType_h

#include <WebKit/WKBase.h>

// The function returns a +1 reference to its caller, which Swift takes ownership of.
#if defined(__has_attribute)
#if __has_attribute(swift_attr)
#define WK_SWIFT_RETURNS_RETAINED __attribute__((swift_attr("returns_retained")))
#endif
#endif
#ifndef WK_SWIFT_RETURNS_RETAINED
#define WK_SWIFT_RETURNS_RETAINED
#endif

#ifdef __cplusplus
extern "C" {
#endif

WK_EXPORT WKTypeID WKGetTypeID(WKTypeRef type);

WK_EXPORT WKTypeRef WKRetain(WKTypeRef type);
WK_EXPORT void WKRelease(WKTypeRef type);

#ifdef __cplusplus
}

// Retain and release for the handle types that Swift imports as shared references.
// FIXME: Swift does not accept WKRetain and WKRelease (const void*) as a shared reference's retain and release
// functions; remove these when it does.
struct OpaqueWKWebsiteDataStore;
struct OpaqueWKWebsiteDataConfigurationStore;
struct OpaqueWKString;
struct OpaqueWKArray;
struct OpaqueWKData;
struct OpaqueWKURL;
__attribute__((swift_attr("unsafe"))) static inline void WKRetainWebsiteDataStore(const struct OpaqueWKWebsiteDataStore* handle) { WKRetain(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKReleaseWebsiteDataStore(const struct OpaqueWKWebsiteDataStore* handle) { WKRelease(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKRetainWebsiteDataStoreConfiguration(const struct OpaqueWKWebsiteDataConfigurationStore* handle) { WKRetain(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKReleaseWebsiteDataStoreConfiguration(const struct OpaqueWKWebsiteDataConfigurationStore* handle) { WKRelease(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKRetainString(const struct OpaqueWKString* handle) { WKRetain(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKReleaseString(const struct OpaqueWKString* handle) { WKRelease(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKRetainArray(const struct OpaqueWKArray* handle) { WKRetain(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKReleaseArray(const struct OpaqueWKArray* handle) { WKRelease(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKRetainData(const struct OpaqueWKData* handle) { WKRetain(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKReleaseData(const struct OpaqueWKData* handle) { WKRelease(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKRetainURL(const struct OpaqueWKURL* handle) { WKRetain(handle); }
__attribute__((swift_attr("unsafe"))) static inline void WKReleaseURL(const struct OpaqueWKURL* handle) { WKRelease(handle); }
#endif

#endif /* WKType_h */
