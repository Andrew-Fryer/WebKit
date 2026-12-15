// Duplicate getters and setters in object literals: a later definition of a name overrides the earlier one, whether a
// getter, a setter, a value or a computed key, and an accessor pair survives only when nothing overrides it after.

function assertEq(actual, expected) {
    if (actual !== expected)
        throw new Error("bad value: " + actual + ", expected " + expected);
}

function describe(o, name) {
    let d = Object.getOwnPropertyDescriptor(o, name);
    if (!d)
        return "none";
    if ("value" in d)
        return "value:" + d.value;
    let s = "";
    s += d.get ? "get:" + d.get.call(o) : "noget";
    s += d.set ? ",set" : ",noset";
    return s;
}

function make(k) {
    return [
        { get a() { return 1; }, get a() { return 2; } },
        { set a(v) { }, get a() { return 3; }, set a(v) { this.b = v; } },
        { get a() { return 4; }, a: 5 },
        { a: 6, get a() { return 7; } },
        { get a() { return 8; }, set a(v) { }, a: 9, get a() { return 10; } },
        { get a() { return 11; }, [k]: 12 },
        { [k]: 13, get a() { return 14; }, set a(v) { } },
        { get a() { return 15; }, set b(v) { }, get b() { return 16; }, get a() { return 17; }, set a(v) { } },
        { get a() { return 18; }, a: 19, set a(v) { } },
        { get "a"() { return 20; }, get 'a'() { return 21; }, get 1() { return 22; }, get 1.0() { return 23; } },
        { __proto__: null, get a() { return 24; }, set a(v) { }, get a() { return 25; } },
        { get a() { return 26; }, ...{ a: 27 }, get a() { return 28; } },
        { set a(v) { }, a: 29, set a(v) { } },
    ];
}

let expected = [
    "get:2,noset",
    "get:3,set",
    "value:5",
    "get:7,noset",
    "get:10,noset",
    "value:12",
    "get:14,set",
    "get:17,set|get:16,set",
    "noget,set",
    "get:21,noset|get:23,noset",
    "get:25,set",
    "get:28,noset",
    "noget,set",
];

for (let i = 0; i < 200; ++i) {
    let objects = make("a");
    for (let j = 0; j < objects.length; ++j) {
        let o = objects[j];
        let got = describe(o, "a");
        if (j === 7)
            got += "|" + describe(o, "b");
        if (j === 9)
            got += "|" + describe(o, "1");
        assertEq(got, expected[j]);
    }
}
