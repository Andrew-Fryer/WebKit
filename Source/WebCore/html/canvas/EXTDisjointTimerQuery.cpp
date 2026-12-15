/*
 * Copyright 2023 The Chromium Authors. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1.  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 * 2.  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"

#if ENABLE(WEBGL)

#include "EXTDisjointTimerQuery.h"

#include "ContextDestructionObserverInlines.h"
#include "EventLoop.h"
#include "ScriptExecutionContext.h"
#include "ScriptExecutionContextInlines.h"
#include "WebGLRenderingContext.h"
#include "WebGLTimerQueryEXT.h"
#include <wtf/Lock.h>
#include <wtf/Locker.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(EXTDisjointTimerQuery);

EXTDisjointTimerQuery::EXTDisjointTimerQuery(WebGLRenderingContext& context)
    : WebGLExtension(context, WebGLExtensionName::EXTDisjointTimerQuery)
{
    protect(context.graphicsContextGL())->enableExtension(GCGLExtension::EXT_disjoint_timer_query);
}

EXTDisjointTimerQuery::~EXTDisjointTimerQuery() = default;

Ref<WebGLTimerQueryEXT> EXTDisjointTimerQuery::createQueryEXT()
{
    if (isContextLost())
        return WebGLTimerQueryEXT::createLost();
    return WebGLTimerQueryEXT::create(context().get());
}

void EXTDisjointTimerQuery::deleteQueryEXT(RefPtr<WebGLTimerQueryEXT> query)
{
    if (isContextLost())
        return;
    Ref context = this->context();

    Locker locker { context->objectGraphLock() };

    context->deleteQueryEXTBody(WebGLObjectGraphLockHeld { locker, context->objectGraphLock() }, query.get());
}

void EXTDisjointTimerQuery::beginQueryEXT(GCGLenum target, WebGLTimerQueryEXT& query)
{
    if (isContextLost())
        return;
    Ref context = this->context();

    Locker locker { context->objectGraphLock() };

    context->beginQueryEXTBody(WebGLObjectGraphLockHeld { locker, context->objectGraphLock() }, target, query);
}

void EXTDisjointTimerQuery::endQueryEXT(ScriptExecutionContext& scriptExecutionContext, GCGLenum target)
{
    if (isContextLost())
        return;
    Ref context = this->context();

    Locker locker { context->objectGraphLock() };

    RefPtr query = context->endQueryEXTBody(WebGLObjectGraphLockHeld { locker, context->objectGraphLock() }, target);
    if (!query)
        return;

    // A query's result must not be made available until control has returned to the user agent's main loop.
    protect(scriptExecutionContext.eventLoop())->queueMicrotask(scriptExecutionContext.vm(), [query = query.releaseNonNull()] {
        query->makeResultAvailable();
    });
}

void EXTDisjointTimerQuery::queryCounterEXT(ScriptExecutionContext& scriptExecutionContext, WebGLTimerQueryEXT& query, GCGLenum target)
{
    if (!queryCounterEXTBody(query, target))
        return;

    // A query's result must not be made available until control has returned to the user agent's main loop.
    protect(scriptExecutionContext.eventLoop())->queueMicrotask(scriptExecutionContext.vm(), [query = protect(query)] {
        query->makeResultAvailable();
    });
}

WebGLAny EXTDisjointTimerQuery::getQueryObjectEXT(WebGLTimerQueryEXT& query, GCGLenum pname)
{
    if (isContextLost())
        return nullptr;
    Ref context = this->context();
    return context->getQueryObjectEXTBody(query, pname);
}

} // namespace WebCore

#endif // ENABLE(WEBGL)
