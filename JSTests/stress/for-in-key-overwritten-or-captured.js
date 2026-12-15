// A for-in loop's fast property reads (op_enumerator_get_by_val) are rewritten as ordinary reads
// when the loop key is reassigned or captured, including when the read sits behind hasOwnProperty.

function assertEq(actual, expected) {
    if (actual !== expected)
        throw new Error("bad value: " + actual + ", expected " + expected);
}

function reassigned(o) {
    let sum = "";
    for (let k in o) {
        sum += o[k];
        k = "b";
        sum += o[k];
    }
    return sum;
}

function reassignedVar(o) {
    let sum = "";
    for (var k in o) {
        if (k === "a")
            k = "c";
        sum += o[k];
    }
    return sum + k;
}

function captured(o) {
    let fs = [];
    let sum = "";
    for (let k in o) {
        sum += o[k];
        fs.push(() => k);
    }
    return sum + fs.map(f => f()).join("");
}

function capturedAndReassigned(o) {
    let sum = "";
    for (var k in o) {
        let f = () => { k = "a"; };
        sum += o[k];
        f();
        sum += o[k];
    }
    return sum;
}

function behindHasOwnProperty(o) {
    let sum = "";
    for (let k in o) {
        if (o.hasOwnProperty(k)) {
            sum += o[k];
            k = "a";
            sum += o[k];
        }
    }
    return sum;
}

function behindHasOwnPropertyCaptured(o) {
    let fs = [];
    let sum = "";
    for (let k in o) {
        if (!Object.prototype.hasOwnProperty.call(o, k))
            continue;
        sum += o[k];
        fs.push(function () { return k + o[k]; });
    }
    return sum + fs.map(f => f()).join("");
}

function nested(o, p) {
    let sum = "";
    for (let k in o) {
        for (let j in p) {
            sum += o[k] + p[j];
            j = k;
            sum += p[j];
        }
    }
    return sum;
}

let proto = { z: "Z" };
let o = Object.create(proto);
o.a = "A";
o.b = "B";
o.c = "C";
let p = { a: "x", b: "y" };

for (let i = 0; i < 200; ++i) {
    assertEq(reassigned(o), "ABBBCBZB");
    assertEq(reassignedVar(o), "CBCZz");
    assertEq(captured(o), "ABCZabcz");
    assertEq(capturedAndReassigned(o), "AABACAZA");
    assertEq(behindHasOwnProperty(o), "AABACA");
    assertEq(behindHasOwnPropertyCaptured(o), "ABCaAbBcC");
    assertEq(nested(o, p), "AxxAyxBxyByyCxundefinedCyundefinedZxundefinedZyundefined");
}
