/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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

#pragma once

#if ENABLE(CONTENT_EXTENSIONS)

#include <WebCore/ContentExtension.h>
#include <WebCore/ContentExtensionsSwiftTypes.h>
#include <WebCore/ResourceLoadInfo.h>
#include <wtf/HashMap.h>
#include <wtf/ObjectIdentifier.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/ThreadSafeRefCounted.h>
#include <wtf/Vector.h>
#include <wtf/text/StringHash.h>
#include <wtf/text/WTFString.h>

namespace WebCore::ContentExtensions {

// The content rule lists of a ContentExtensionsBackend, by identifier. ordered(index) gives them in the order
// of the identifier map, which is the order of a load's results. Swift holds a collection only by strong references,
// counted by ref() and deref(), which are atomic.
class SWIFT_PRIVATE_FILEID("WebCore/ContentRuleListCollection.swift") ContentRuleListCollection final : public ThreadSafeRefCounted<ContentRuleListCollection> {
    WTF_MAKE_TZONE_ALLOCATED_EXPORT(ContentRuleListCollection, WEBCORE_EXPORT);
public:
    WEBCORE_EXPORT static Ref<ContentRuleListCollection> create();
    WEBCORE_EXPORT ~ContentRuleListCollection();

    WEBCORE_EXPORT void set(const String& identifier, Ref<ContentExtension>&&);
    WEBCORE_EXPORT void remove(const String& identifier);
    WEBCORE_EXPORT void clear();
    // The copy's lists are unordered until updateOrder() is called on the thread the copy moves to, as each
    // ContentExtension's reference count is not atomic.
    Ref<ContentRuleListCollection> isolatedCopy() &&;
    WEBCORE_EXPORT void updateOrder();

    bool isEmpty() const { return m_contentExtensions.isEmpty(); }
    ContentExtension* find(const String& identifier) const { return m_contentExtensions.get(identifier); }
    const HashMap<String, Ref<ContentExtension>>& contentExtensions() const LIFETIME_BOUND { return m_contentExtensions; }

    size_t orderedCount() const { return m_ordered.size(); }
    ContentExtension& ordered(size_t index) const { return m_ordered[index]; }
    // What actionLocations reads of the list at ordered(index) and of this collection, in one call.
    // FIXME: Read ordered(index) from Swift when Swift does not retain a foreign reference it gets from a call at each call.
    ContentExtensionMatchingData matchingData(size_t index) const { return ContentExtensionMatchingData { m_ordered[index].get(), swiftKey() }; }

    // The action indices of the list at ordered(index) for a load, unsorted, before the IgnoreFollowingRules and
    // IgnorePreviousRules actions apply. The strings are passed by value, as a Swift implementation takes them.
    ActionIndices actionLocations(size_t index, String url, String topURL, String frameURL, ResourceFlags) const;

    // The actions at those locations, in the order they apply, with IgnoreFollowingRules and IgnorePreviousRules applied.
    OrderedActions orderedActions(size_t index, String url, String topURL, String frameURL, ResourceFlags) const;

    // The types of the actions every list applies to a load, once IgnoreFollowingRules and IgnorePreviousRules have applied.
    ContentRuleListActionTypes actionTypes(String url, String topURL, String frameURL, ResourceFlags) const;
    // The same types for a load, or none where no list applies to it: with no lists, or an invalid or data URL.
    ContentRuleListActionTypes actionTypesForLoad(ResourceLoadInfo) const;
    bool shouldBlockLoad(ResourceLoadInfo) const;
    // The flags a load's URLs are matched with, or 0 where no list applies to it: with no lists, or an invalid or data URL.
    ResourceFlags flagsForMatching(ResourceLoadInfo) const;
    ContentRuleListLoadDecision loadDecision(ContentRuleListLoadInputs, bool urlIsUpgradable, String url, String topURL, String frameURL, ResourceFlags) const;

    // What a load's modify-headers actions, sorted highest priority first, and its redirect actions do to a request
    // with this URL and these header fields.
    static ContentRuleListRequestRewrite requestRewrite(URL, HTTPHeaderMap, ModifyHeadersActions, RedirectActionsWithBaseURLs);

    // The key of this collection's matchers in the Swift table that holds them.
    uint64_t swiftKey() const { return m_swiftKey.toUInt64(); }

private:
    ContentRuleListCollection() = default;

    void updateMatchers();
    void moveState(ContentRuleListCollection&);
    static void destroyState(uint64_t swiftKey);

    HashMap<String, Ref<ContentExtension>> m_contentExtensions;
    Vector<Ref<ContentExtension>> m_ordered;
    AtomicObjectIdentifier<ContentRuleListCollection> m_swiftKey { AtomicObjectIdentifier<ContentRuleListCollection>::generate() };
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

} // namespace WebCore::ContentExtensions

#endif // ENABLE(CONTENT_EXTENSIONS)
