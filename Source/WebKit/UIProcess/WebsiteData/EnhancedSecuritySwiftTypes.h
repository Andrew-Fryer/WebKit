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

#include "WebsiteDataSwiftTypes.h"
#include <WebCore/RegistrableDomain.h>
#include <wtf/CompletionHandler.h>
#include <wtf/CrossThreadCopier.h>
#include <wtf/HashSet.h>
#include <wtf/Vector.h>

namespace WebKit {

// What the enhanced-security sites holder's Swift entry points take, beside the aliases of WebsiteDataSwiftTypes.h.
using RegistrableDomainVector = Vector<WebCore::RegistrableDomain>;
using RegistrableDomainSetHandlerBox = CompletionHandlerBox<void(RegistrableDomainHashSet&&)>;

// What the isolated-site state's entry points take and answer with. A completion handler a Swift entry keeps past its
// return comes as a box: the caller makes it with create(), which Swift cannot call, and Swift keeps it
// in WebsiteDataHandlerHolder.swift.
// FIXME: Remove these when the code that makes these handlers moves to Swift.
using VoidHandlerBox = CompletionHandlerBox<void()>;
using RegistrableDomainVectorHandlerBox = CompletionHandlerBox<void(RegistrableDomainVector&&)>;

// Swift can call HashSet::add only as `unsafe`.
inline void addRegistrableDomain(RegistrableDomainHashSet& set, const WebCore::RegistrableDomain& domain)
{
    set.add(domain);
}

// FIXME: Swift cannot call HashSet::removeIf.
inline void removeRegistrableDomains(RegistrableDomainHashSet& set, const RegistrableDomainHashSet& domains)
{
    set.removeIf([&](auto& domain) {
        return domains.contains(domain);
    });
}

// FIXME: Swift cannot call copyToVector.
// The set is taken by non-const reference so that Swift passes the table itself: a copy of a HashSet lays its entries out
// again (its copy constructor adds them in iteration order to a table of the best size for their count), and the order
// the C++ code iterated them in is what the callers observe.
inline RegistrableDomainVector registrableDomainVector(RegistrableDomainHashSet& set)
{
    return copyToVector(set);
}

// The holder's fetches answered crossThreadCopy(WTF::move(set)) (EnhancedSecuritySitesHolder.cpp), whose copy adds the
// entries to a table reserved for their count.
inline RegistrableDomainHashSet crossThreadCopyRegistrableDomains(RegistrableDomainHashSet& set)
{
    return crossThreadCopy(WTF::move(set));
}

// FIXME: RegistrableDomain::string() returns a reference, which Swift does not import.
inline String registrableDomainString(const WebCore::RegistrableDomain& domain)
{
    return domain.string();
}

} // namespace WebKit
