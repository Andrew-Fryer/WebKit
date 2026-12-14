/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 * Copyright (C) 2003-2011, 2014, 2026 Apple Inc. All rights reserved.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public License
 * along with this library; see the file COPYING.LIB.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 * Boston, MA 02110-1301, USA.
 *
 */

#pragma once

#include "CSSSelectorList.h"
#include "CommonAtomStrings.h"
#include <wtf/Forward.h>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/Markable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/text/AtomString.h>
#include <wtf/text/AtomStringHash.h>

namespace WebCore {

class StyleRule;
class StyleRuleScope;

namespace Style {

class RuleData;

struct MatchElement {
    enum class Relation : uint8_t {
        Subject,
        Parent,
        Ancestor,
        DirectSibling,
        IndirectSibling,
        AnySibling,
        ParentSibling,
        AncestorSibling,
        ParentAnySibling,
        AncestorAnySibling,
        Host,
        HostChild
    };

    enum class HasRelation : uint8_t {
        Child,
        Descendant,
        DirectSibling,
        IndirectSibling,
        SiblingChild,
        SiblingDescendant,
        HostDescendant,
    };

    Relation relation;
    Markable<HasRelation> hasRelation;

    bool operator==(const MatchElement&) const = default;
    unsigned hash() const { return pairIntHash(static_cast<unsigned>(relation), hasRelation ? static_cast<unsigned>(*hasRelation) : 255u); }
};

enum class IsNegation : bool { No, Yes };

using PseudoClassInvalidationKey
    SWIFT_UNAVAILABLE_IN_SWIFT = std::tuple<unsigned, uint8_t, AtomString>;

struct SWIFT_NONSENDABLE RuleFeatureSet {
    void add(const RuleFeatureSet&);
    void clear();

    HashSet<AtomString> idsInRules;

    bool usesFirstLineRules { false };
    bool usesFirstLetterRules { false };
    bool hasStartingStyleRules { false };
    bool usesHasPseudoClass { false };
};

enum class InvalidationKeyType : uint8_t { Universal = 1, Class, Id, Attribute, Tag };

} // namespace Style
} // namespace WebCore
