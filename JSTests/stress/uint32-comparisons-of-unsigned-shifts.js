// A comparison of unsigned shifts is emitted as a uint32 comparison, and the shifts it compares skip op_unsigned.
// More than eight such shifts in one function, and one inside a finally body, which is emitted more than once.

function assertEq(actual, expected) {
    if (actual !== expected)
        throw new Error("bad value: " + actual + ", expected " + expected);
}

function many(a, b, c, d) {
    let n = 0;
    if ((a >>> 0) < (b >>> 0)) n += 1;
    if ((a >>> 1) <= (c >>> 0)) n += 2;
    if ((b >>> 0) > (d >>> 2)) n += 4;
    if ((c >>> 3) >= (a >>> 0)) n += 8;
    if ((d >>> 0) < 7) n += 16;
    if (5 < (a >>> 4)) n += 32;
    if ((b >>> 5) <= (d >>> 1)) n += 64;
    if ((c >>> 0) > (b >>> 6)) n += 128;
    if ((d >>> 7) >= (c >>> 0)) n += 256;
    if ((a >>> 8) < (d >>> 0)) n += 512;
    if ((b >>> 0) >= (a >>> 9)) n += 1024;
    let x = (a >>> 0) < (c >>> 0);
    let y = (d >>> 0) > (b >>> 0);
    let z = a >>> 0;
    return n + (x ? 2048 : 0) + (y ? 4096 : 0) + z;
}

function inFinally(a, b) {
    let r = 0;
    for (let i = 0; i < 2; ++i) {
        try {
            if (i)
                throw new Error("e");
            r += 1;
        } catch (e) {
            r += 10;
        } finally {
            if ((a >>> 0) < (b >>> 0))
                r += 100;
            r += (b >>> 0) >= (a >>> 1) ? 1000 : 0;
        }
    }
    return r;
}

function inFinallyWithJumps(a, b) {
    let r = 0;
    outer: for (let i = 0; i < 3; ++i) {
        try {
            if (i === 0)
                continue;
            if (i === 1)
                break outer;
        } finally {
            r += (a >>> 0) <= (b >>> 0) ? 1 : 100;
        }
    }
    try {
        return r;
    } finally {
        r = (a >>> 0) > (b >>> 0) ? -1 : -2;
    }
}

let expected = [];
let inputs = [[1, 2, 3, 4], [-1, 2, -3, 4], [1 << 31, -1, 7, 0], [0, 0, 0, 0], [12345, -99, 65536, -7]];
for (let i = 0; i < 300; ++i) {
    for (let [a, b, c, d] of inputs) {
        let e = 0;
        if ((a >>> 0) < (b >>> 0)) e += 1;
        if ((a >>> 1) <= (c >>> 0)) e += 2;
        if ((b >>> 0) > (d >>> 2)) e += 4;
        if ((c >>> 3) >= (a >>> 0)) e += 8;
        if ((d >>> 0) < 7) e += 16;
        if (5 < (a >>> 4)) e += 32;
        if ((b >>> 5) <= (d >>> 1)) e += 64;
        if ((c >>> 0) > (b >>> 6)) e += 128;
        if ((d >>> 7) >= (c >>> 0)) e += 256;
        if ((a >>> 8) < (d >>> 0)) e += 512;
        if ((b >>> 0) >= (a >>> 9)) e += 1024;
        let x = Number(a >>> 0) < Number(c >>> 0);
        let y = Number(d >>> 0) > Number(b >>> 0);
        assertEq(many(a, b, c, d), e + (x ? 2048 : 0) + (y ? 4096 : 0) + (a >>> 0));
    }
    assertEq(inFinally(1, 2), 2211);
    assertEq(inFinally(-1, 2), 10 + 1);
    assertEq(inFinally(3, -1), 2211);
    assertEq(inFinallyWithJumps(1, 2), 2);
    assertEq(inFinallyWithJumps(-1, 2), 200);
}
