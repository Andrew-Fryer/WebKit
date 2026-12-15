// The Swift bytecode generator keeps one generator's tables of plain values (registers, labels, label scopes,
// constant maps, control flow stacks), emptied, for the next generator, and frees them instead when they hold more
// than 256 KB (GeneratorScratch, ParsedRootSwift.swift). Generate functions whose tables fall on both sides of that
// size, in both orders, each kind of table used heavily just before a function that uses it lightly, so a reused
// table never changes code.

function assert(b, message) {
    if (!b)
        throw new Error("bad: " + message);
}

// `count` distinct property names (identifier constants) and `count` locals: 16 bytes of identifier map and 8 of
// register per name, and the map's index past 8 entries. 20 and 500 keep well under 256 KB; 12000 (about 400 KB
// of tables) is over it.
function wide(count) {
    let parts = ["let o = {}; let s = 0;"];
    for (let i = 0; i < count; ++i)
        parts.push("let v" + i + " = " + i + "; o.p" + i + " = v" + i + "; s += o.p" + i + ";");
    parts.push("return s;");
    return new Function(parts.join("\n"));
}

function wideExpected(count) {
    return count * (count - 1) / 2;
}

// Labels, label scopes, try ranges, finally contexts, optional chains, numbers and strings: light uses after heavy ones.
function controlFlow(depth) {
    let parts = ["let s = 0; let o = { a: { b: 1 } };"];
    for (let i = 0; i < depth; ++i)
        parts.push("l" + i + ": for (let i" + i + " = 0; i" + i + " < 2; ++i" + i + ") { try {");
    parts.push("s += (o?.a?.b ?? 0) + 'x'.length + 0.5 * 2; if (s > 1000000) break l0; continue;");
    for (let i = depth - 1; i >= 0; --i)
        parts.push("} finally { s += 1; } }");
    parts.push("return s;");
    return new Function(parts.join("\n"));
}

function controlFlowExpected(depth) {
    // 2^depth innermost runs adding 3; the finally of level i runs 2^(i+1) times.
    let s = Math.pow(2, depth) * 3;
    for (let i = 0; i < depth; ++i)
        s += Math.pow(2, i + 1);
    return s;
}

// A call as wide as `count` arguments, nested `nesting` deep (several calls' register ranges live at once).
function calls(count, nesting) {
    let args = [];
    for (let i = 0; i < count; ++i)
        args.push(String(i));
    let call = "f(" + args.join(", ") + ")";
    for (let i = 1; i < nesting; ++i)
        call = "f(" + call + ", " + args.slice(1).join(", ") + ")";
    return new Function("function f(...a) { return a.reduce((x, y) => x + y, 0); } return " + call + ";");
}

function callsExpected(count, nesting) {
    let step = count * (count - 1) / 2;
    return step * nesting;
}

class Private {
    #a = 1;
    #b = 2;
    get sum() { return this.#a + this.#b; }
}

const sizes = [20, 500, 12000, 20, 12000, 500, 20];
let alive = [];
for (let round = 0; round < 2; ++round) {
    for (let size of sizes) {
        let f = wide(size);
        assert(f() === wideExpected(size), "wide " + size);
        let g = controlFlow(size > 1000 ? 12 : 2);
        assert(g() === controlFlowExpected(size > 1000 ? 12 : 2), "control flow after " + size);
        let h = calls(size > 1000 ? 200 : 3, size > 1000 ? 12 : 1);
        assert(h() === callsExpected(size > 1000 ? 200 : 3, size > 1000 ? 12 : 1), "calls after " + size);
        assert(new Private().sum === 3, "private names after " + size);
        try {
            eval("(function () { let x = " + size + "; return x +; })");
            assert(false, "the failing eval parsed");
        } catch (e) {
            assert(e instanceof SyntaxError, "failing eval " + size);
        }
        alive.push(f, g, h);
        if (alive.length > 9)
            alive.splice(0, 3);
        for (let i = 0; i < alive.length; i += 3)
            assert(typeof alive[i]() === "number" && typeof alive[i + 1]() === "number" && typeof alive[i + 2]() === "number", "alive");
    }
}
