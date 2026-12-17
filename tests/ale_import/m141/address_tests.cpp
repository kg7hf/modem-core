// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Paul R. Decker (KG7HF)

// Address-algebra tests: A.5.2.4 address types and Table A-XI (printed p.77).
//
// The table IS the oracle here. Every row of Table A-XI is asserted below - the
// standard, selective and global All/AnyCall patterns, the null and in-link special
// addresses, and the two patterns the table marks NOT PERMITTED. The wildcard rules
// (A.5.2.4.9) and the selective last-character rules (A.5.2.4.7/.8) are then checked
// against worked cases, and the pertinence gate (who a call is addressed to) against
// the individual, net-member, global-broadcast, null and in-link cases.

#include "modem/m141/words/ale_address.hpp"
#include "tests/ale_import/m141/ale_2g_test_support.hpp"

namespace modem_test
{

using ::modem::m141::Ale2GAddressKind;
using ::modem::m141::ale_address_pertains;
using ::modem::m141::ale_call_requests_response;
using ::modem::m141::ale_classify_address;
using ::modem::m141::ale_is_basic38;
using ::modem::m141::ale_is_basic38_alnum;
using ::modem::m141::ale_selective_matches;
using ::modem::m141::ale_wildcard_matches;

namespace
{

using namespace modem::m141;

void test_basic38_alphabet() noexcept
{
    CHECK(ale_is_basic38_alnum('A'));
    CHECK(ale_is_basic38_alnum('Z'));
    CHECK(ale_is_basic38_alnum('0'));
    CHECK(ale_is_basic38_alnum('9'));
    CHECK(!ale_is_basic38_alnum('@')); // stuff is not one of the 36 alphanumerics
    CHECK(!ale_is_basic38_alnum('?')); // nor is the wildcard
    CHECK(!ale_is_basic38_alnum('a')); // Basic-38 is upper-case only
    CHECK(!ale_is_basic38_alnum('-'));

    // The full Basic-38 subset is the 36 alphanumerics plus '@' and '?'.
    CHECK(ale_is_basic38('A'));
    CHECK(ale_is_basic38('@'));
    CHECK(ale_is_basic38('?'));
    CHECK(!ale_is_basic38('a'));
    CHECK(!ale_is_basic38('/'));
    CHECK(!ale_is_basic38(' '));
}

// Every row of Table A-XI, in the table's order.
void test_table_a_xi_classification() noexcept
{
    // "STANDARD" and STUFF rows: ordinary individual addresses.
    CHECK(ale_classify_address("ABC") == Ale2GAddressKind::individual);
    CHECK(ale_classify_address("AB@") == Ale2GAddressKind::individual); // STUFF-1
    CHECK(ale_classify_address("A@@") == Ale2GAddressKind::individual); // STUFF-2

    // WILD rows: any '?' in an ordinary address makes it a wildcard call.
    CHECK(ale_classify_address("AB?") == Ale2GAddressKind::wildcard); // WILD-1
    CHECK(ale_classify_address("A?C") == Ale2GAddressKind::wildcard); // WILD-1
    CHECK(ale_classify_address("?BC") == Ale2GAddressKind::wildcard); // WILD-1
    CHECK(ale_classify_address("A??") == Ale2GAddressKind::wildcard); // WILD-2
    CHECK(ale_classify_address("?B?") == Ale2GAddressKind::wildcard); // WILD-2
    CHECK(ale_classify_address("??C") == Ale2GAddressKind::wildcard); // WILD-2
    CHECK(ale_classify_address("???") == Ale2GAddressKind::wildcard); // WILD-3
    CHECK(ale_classify_address("A?@") == Ale2GAddressKind::wildcard); // WILD-1 STUFF-1
    CHECK(ale_classify_address("?B@") == Ale2GAddressKind::wildcard); // WILD-1 STUFF-1
    CHECK(ale_classify_address("??@") == Ale2GAddressKind::wildcard); // WILD-2 STUFF-2
    CHECK(ale_classify_address("?@@") == Ale2GAddressKind::wildcard); // WILD-1 STUFF-2

    // Double-selective AnyCall rows.
    CHECK(ale_classify_address("@AB") == Ale2GAddressKind::double_selective_anycall); // DSA
    CHECK(ale_classify_address("@A?") == Ale2GAddressKind::double_selective_anycall); // DSA WILD-1

    // NOT-PERMITTED rows.
    CHECK(ale_classify_address("@?B") == Ale2GAddressKind::invalid); // use SELECTIVE ANYCALL
    CHECK(ale_classify_address("@??") == Ale2GAddressKind::invalid); // use GLOBAL ANYCALL

    // The named special patterns.
    CHECK(ale_classify_address("@@A") == Ale2GAddressKind::selective_anycall);
    CHECK(ale_classify_address("@@?") == Ale2GAddressKind::global_anycall);
    CHECK(ale_classify_address("@A@") == Ale2GAddressKind::selective_allcall);
    CHECK(ale_classify_address("@?@") == Ale2GAddressKind::global_allcall);
    CHECK(ale_classify_address("@@@") == Ale2GAddressKind::null);
    CHECK(ale_classify_address("?@?") == Ale2GAddressKind::inlink);

    // A non-Basic-38 character anywhere is invalid.
    CHECK(ale_classify_address("A-C") == Ale2GAddressKind::invalid);
    CHECK(ale_classify_address("abc") == Ale2GAddressKind::invalid);

    // Extended addresses classify on their whole length: individual, or wildcard if a
    // '?' appears (the special three-character patterns cannot occur here).
    CHECK(ale_classify_address("KG7HF") == Ale2GAddressKind::individual);
    CHECK(ale_classify_address("KG7H?") == Ale2GAddressKind::wildcard);
}

void test_wildcard_matching() noexcept
{
    // A.5.2.4.9: '?' matches any alphanumeric in the same position; the rest exact.
    CHECK(ale_wildcard_matches("AB?", "ABC"));
    CHECK(ale_wildcard_matches("AB?", "AB7"));
    CHECK(ale_wildcard_matches("?BC", "XBC"));
    CHECK(ale_wildcard_matches("A?C", "A5C"));
    CHECK(ale_wildcard_matches("???", "XYZ"));
    CHECK(ale_wildcard_matches("KG7H?", "KG7HF"));

    // A fixed character that differs is no match.
    CHECK(!ale_wildcard_matches("AB?", "AXC"));
    CHECK(!ale_wildcard_matches("?BC", "ABD"));

    // Lengths (significant, fill stripped) must be equal - A.5.2.4.9.
    CHECK(!ale_wildcard_matches("AB?", "AB"));   // self shorter
    CHECK(!ale_wildcard_matches("???", "ABCD")); // self longer
    CHECK(ale_wildcard_matches("AB?", "ABC@"));  // trailing stuff stripped, then 3 == 3

    // '?' substitutes only for the 36 alphanumerics, never for the stuff character.
    CHECK(!ale_wildcard_matches("??", "A@")); // the '@' position is not an alphanumeric
}

void test_selective_matching() noexcept
{
    // A.5.2.4.8 selective AnyCall @@A: the last character must be 'A'.
    CHECK(ale_selective_matches("@@C", "ABC"));
    CHECK(ale_selective_matches("@@F", "KG7HF"));
    CHECK(!ale_selective_matches("@@A", "ABC"));

    // A.5.2.4.7 selective AllCall @A@: same last-character rule, selector in the middle.
    CHECK(ale_selective_matches("@C@", "ABC"));
    CHECK(!ale_selective_matches("@B@", "ABC"));

    // A.5.2.4.8 double-selective AnyCall @AB: the last two characters must be "BC".
    CHECK(ale_selective_matches("@BC", "ABC"));
    CHECK(ale_selective_matches("@HF", "KG7HF"));
    CHECK(!ale_selective_matches("@AB", "ABC")); // last two of ABC are "BC", not "AB"

    // A '?' inside the selective suffix matches any alphanumeric (DSA WILD-1, @A?).
    CHECK(ale_selective_matches("@H?", "KG7HF")); // last two H,<any alnum>
    CHECK(!ale_selective_matches("@X?", "KG7HF"));

    // A suffix longer than the self address cannot match.
    CHECK(!ale_selective_matches("@AB", "C"));
}

void test_pertinence_gate() noexcept
{
    // Individual (and net/group member) addresses: exact match on the named address.
    CHECK(ale_address_pertains("ABC", "ABC", false));
    CHECK(!ale_address_pertains("ABC", "XYZ", false));
    CHECK(ale_address_pertains("KG7HF", "KG7HF", false));
    CHECK(ale_address_pertains("ABC@", "ABC", false)); // trailing stuff is stripped both sides

    // A net address is just another self address the member holds - the caller checks
    // each self address in turn, and a net member matches on the net address.
    CHECK(ale_address_pertains("NET1", "NET1", false)); // called on the common net address

    // Global broadcasts pertain to every station.
    CHECK(ale_address_pertains("@?@", "ABC", false)); // global AllCall
    CHECK(ale_address_pertains("@@?", "XYZ", false)); // global AnyCall

    // A null address pertains to nobody (A.5.2.4.11).
    CHECK(!ale_address_pertains("@@@", "ABC", false));

    // The in-link address pertains only while linked (A.5.2.4.12).
    CHECK(ale_address_pertains("?@?", "ABC", true));
    CHECK(!ale_address_pertains("?@?", "ABC", false));

    // Wildcard and selective calls route through their matchers.
    CHECK(ale_address_pertains("AB?", "ABC", false));
    CHECK(!ale_address_pertains("AB?", "XBC", false));
    CHECK(ale_address_pertains("@@F", "KG7HF", false)); // selective AnyCall, last char F
    CHECK(!ale_address_pertains("@@A", "KG7HF", false));

    // A NOT-PERMITTED pattern is never pertinent.
    CHECK(!ale_address_pertains("@?B", "ABC", false));
}

void test_requests_response_policy() noexcept
{
    // A.5.2.4.7/.8, A.5.5.4.4/.6: AllCalls and nulls want no reply; AnyCalls,
    // wildcard calls and ordinary calls do.
    CHECK(ale_call_requests_response(Ale2GAddressKind::individual));
    CHECK(ale_call_requests_response(Ale2GAddressKind::wildcard));
    CHECK(ale_call_requests_response(Ale2GAddressKind::global_anycall));
    CHECK(ale_call_requests_response(Ale2GAddressKind::selective_anycall));
    CHECK(ale_call_requests_response(Ale2GAddressKind::double_selective_anycall));

    CHECK(!ale_call_requests_response(Ale2GAddressKind::global_allcall));
    CHECK(!ale_call_requests_response(Ale2GAddressKind::selective_allcall));
    CHECK(!ale_call_requests_response(Ale2GAddressKind::null));
    CHECK(!ale_call_requests_response(Ale2GAddressKind::inlink));
    CHECK(!ale_call_requests_response(Ale2GAddressKind::invalid));
}

} // namespace

void run_ale_2g_address_tests() noexcept
{
    test_basic38_alphabet();
    test_table_a_xi_classification();
    test_wildcard_matching();
    test_selective_matching();
    test_pertinence_gate();
    test_requests_response_policy();
}

} // namespace modem_test
