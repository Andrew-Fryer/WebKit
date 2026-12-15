// The Swift parser reserves its case clauses, parameters, pattern entries and class expressions by the source's
// length, for at most the first 98,304 characters (ASTArena.maximumEstimatedSourceLength), and grows a capped list
// to the estimate for the whole source once it is full; the reservations are worked out when a list first grows.
// Parse programs and function bodies on both sides of that length, making more of each than the capped reservation
// holds, and check what each computes.

function assert(b, message) {
    if (!b)
        throw new Error("bad: " + message);
}

// Each item is about 370 characters: 200 items are under 98,304 characters, 1000 over. An item makes 3 case
// clauses, 4 parameters, 2 array and 2 object pattern entries and one class expression.
function item(i) {
    return `
        function f${i}(a, [b, c], {d, e}, ...rest) {
            let C = class { m() { return ${i}; } };
            switch (a) {
            case 0: return b + c;
            case 1: return d + e;
            default: return new C().m() + rest.length;
            }
        }
        s += f${i}(0, [1, 2], {d: 3, e: 4}) + f${i}(1, [1, 2], {d: 3, e: 4}) + f${i}(2, [], {}, 5, 6);
    `;
}

function program(count, padding) {
    let source = "var s = 0;\n/*" + " ".repeat(padding) + "*/\n";
    for (let i = 0; i < count; ++i)
        source += item(i);
    return source + "s;";
}

function expected(count) {
    // 3 + 7 + (i + 2) per item.
    return count * 12 + (count * (count - 1)) / 2;
}

// One function whose body is `count` blocks of a local, a branch and a loop: 2000 blocks are about 168,000
// characters, over the length the capped reservations stop at; 100 are under it.
function longBody(count) {
    let body = "var t = 0;\n";
    for (let i = 0; i < count; ++i)
        body += `{ let v${i} = ${i}; if (v${i} & 1) t += v${i}; else for (let j = 0; j < 1; ++j) t -= 1; }\n`;
    return `(function () { ${body} return t; })()`;
}

function longBodyExpected(count) {
    let t = 0;
    for (let i = 0; i < count; ++i)
        t += (i & 1) ? i : -1;
    return t;
}

for (let round = 0; round < 2; ++round) {
    assert((0, eval)(program(200, 0)) === expected(200), "200 items");
    assert((0, eval)(program(1000, 0)) === expected(1000), "1000 items");
    assert((0, eval)(program(10, 100000)) === expected(10), "10 items padded over the length");
    assert((0, eval)(program(1, 0)) === expected(1), "1 item");
    assert((0, eval)(longBody(100)) === longBodyExpected(100), "short body");
    assert((0, eval)(longBody(2000)) === longBodyExpected(2000), "long body");
}
