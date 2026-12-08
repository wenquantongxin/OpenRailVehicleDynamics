#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <filesystem>
#include <initializer_list>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <string_view>

// Strict reading of human-authored product configuration, shared by every
// record this module loads.
//
// This header is not installed and nlohmann's types do not appear in any public
// ORVD interface: a consumer of an installed ORVD receives typed objects and
// never learns which parser produced them. The rules here are the ones a
// human-authored file has to satisfy before its numbers are allowed to decide a
// product result — duplicate keys, unknown keys, missing keys, wrong types, and
// numbers the file states but binary64 cannot hold.
//
// There is deliberately no schema engine, no field table and no reflection. Each
// record spells out its own keys at the point where it reads them, so a reader
// of that record's loader sees the whole contract in one place.
//
// First-party product JSON deliberately carries no numeric schema or format
// revision. The dedicated loader, its all-and-only key set, the field types and
// the domain invariants are the one current format. When that format changes,
// update the loader, assets, writers, callers, tests and documentation together;
// do not add a version dispatch, legacy reader, alias, default or migration
// branch. A stale document must fail on its unknown old keys or missing current
// keys, while Git history carries provenance. A genuinely different document
// kind needs its own domain name, value type and loader rather than another
// integer in this format.

namespace orvd::configuration::strict_json {

using Json = nlohmann::json;

// Reads the whole file as bytes. `what` names the kind of configuration for the
// diagnostic, for example "track geometry configuration".
//
// Throws std::runtime_error when the file cannot be opened or cannot be read to
// its end; both diagnostics name the path.
[[nodiscard]] std::string ReadWholeFile(const std::filesystem::path& configuration_path,
                                        std::string_view what);

// Writes one JSON value and a final newline. A negative indent selects compact JSON.
void WriteJsonFile(const std::filesystem::path& path, const Json& value, int indent = -1);

// Parses one document under the strict rules and returns the resulting DOM.
//
// A SAX pre-pass sees what a completed DOM has already normalised away: repeated
// object keys, and the raw text of each number. It therefore refuses a duplicate
// key with the full JSON path of the offending object, and refuses a non-zero
// decimal token that underflows binary64 to zero. An embedded NUL is refused
// too: the lexer would treat it as end of input and silently ignore everything
// after it.
//
// Throws std::invalid_argument for any syntax error, duplicate key, embedded
// NUL, or number the document states but binary64 cannot represent.
[[nodiscard]] Json ParseStrictJson(const std::string& document);

// Throws std::invalid_argument reading "<path> must be <expected>".
[[noreturn]] void ThrowExpected(const std::string& path, std::string_view expected);

void RequireObject(const Json& value, const std::string& path);
void RequireArray(const Json& value, const std::string& path);

// An object with optional fields can require a subset of its allowed keys.
void RequireObjectKeys(const Json& object, const std::string& path,
                       std::span<const std::string_view> allowed_keys,
                       std::span<const std::string_view> required_keys);

// The all-and-only rule for one object: every key present must be expected, and
// every expected key must be present. This is what keeps a mistyped key from
// being read as an absent one, and a field nobody reads from sitting unnoticed
// in a product record.
void RequireExactKeys(const Json& object, const std::string& path,
                      std::span<const std::string_view> expected_keys);
inline void RequireExactKeys(const Json& object, const std::string& path,
                             std::initializer_list<std::string_view> expected_keys) {
    RequireExactKeys(object, path, std::span(expected_keys));
}

// A number the document states and binary64 holds exactly enough to use.
//
// A JSON integer states an exact value, so it is refused rather than silently
// rounded when it does not fit binary64's significand. A decimal floating token
// keeps the ordinary binary64 rounding semantics — that is what writing 0.1
// means — except that a non-zero token underflowing all the way to zero is
// refused by the pre-pass, because zero is not what the author wrote.
[[nodiscard]] double RequireFiniteNumber(const Json& value, const std::string& path);

// Checks a typed record's encoded numbers before JSON text serialization, which
// would otherwise replace non-finite floating-point values with null.
void RequireFiniteJsonNumbers(const Json& value, const std::string& path);

[[nodiscard]] std::string RequireString(const Json& value, const std::string& path);
[[nodiscard]] std::filesystem::path ReadFileReferencePath(const Json& value, const std::string& path,
                                                          const char* key = "file");
[[nodiscard]] bool RequireBool(const Json& value, const std::string& path);
[[nodiscard]] std::size_t RequireIndex(const Json& value, const std::string& path);

// A name a record uses to bind itself to something else: non-empty and drawn
// from letters, digits, '.', '_' and '-'. The character set is the point. It
// keeps a stray space or a control character from producing two identifiers
// that compare unequal while reading the same, and it settles now that an
// identifier is a name rather than a path, so no later goal has to defend
// against a path separator reaching a file lookup. `what` names the kind of
// identifier for the diagnostic.
[[nodiscard]] std::string RequireIdentifier(const Json& value, const std::string& path,
                                            std::string_view what);

// The `{x, y, z}` object every three-component quantity in this module is
// written as. Spelling the components out is what lets a diagnostic name the
// offending one.
[[nodiscard]] Eigen::Vector3d RequireFiniteVector3(const Json& value, const std::string& path);

// "<array_path>[<index>]", the path prefix for one element of an array.
[[nodiscard]] std::string ElementPath(const std::string& array_path, std::size_t index);

}  // namespace orvd::configuration::strict_json
