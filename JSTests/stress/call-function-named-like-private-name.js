// A function named like a private name of the engine (assert is @assert) is an ordinary function: the generator tells
// the two apart by identity, not by their characters.
let calls = 0;
function assert(value) { calls++; }
function test() {
    assert(true);
    assert(false);
}
test();
if (calls !== 2)
    throw new Error("assert was called " + calls + " times");
