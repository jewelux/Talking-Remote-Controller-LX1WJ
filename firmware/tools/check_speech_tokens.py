#!/usr/bin/env python3
"""
Check that every word the firmware speaks by name is in kSpeechTexts
(speech_text.cpp), and list the entries it never speaks.

The build cannot catch a misspelled token: the device would read it out as it
is written. This reads the firmware source and checks these tokens against the
table:

  - string literals in the token argument of the speech functions in
    TOKEN_FUNCTIONS, both sides of a ?: included ("on" : "off")
  - the word tables in ui_speech.cpp (static const char* const k...[])
  - the words of every keypad label in kSpokenLabels

The functions in RUNTIME_TOKEN_FUNCTIONS return words that are spoken, or
spelled, at run time. Their literals are not checked, but an entry they name
counts as used. Other tokens made at run time are not seen, so an entry listed
as unused is a candidate to check, not proof. Letters are never listed: the
firmware spells names letter by letter.

A missing entry fails the check; unused ones are only listed.
Only the standard library is used, so CI can run it without a venv.

Usage:
  python firmware/tools/check_speech_tokens.py
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent

# Speech functions whose first argument is a token.
TOKEN_FUNCTIONS = (
    "speakConsoleTokenOrGap",
    "speakFeatureValue",
    "speakLabel",
    "speakOffsetState",
    "speakPrompt",
    "speakReceiver",
    "speakSignedStepValue",
    "speakTextToken",
    "speakToken",
    "speakTokenPercent",
    "speakTokenState",
)

# Functions returning the word for a radio state, which the caller speaks.
RUNTIME_TOKEN_FUNCTIONS = (
    "ft8x7AgcName",
    "modeToken",
)

STRING = r'"(?:\\.|[^"\\\n])*"'
CHAR = r"'(?:\\.|[^'\\\n])*'"
COMMENT_OR_LITERAL = re.compile(rf"//[^\n]*|/\*.*?\*/|{STRING}|{CHAR}", re.S)
LITERAL = re.compile(r'"((?:\\.|[^"\\\n])*)"')
BRACKET_OR_LITERAL = re.compile(rf"{STRING}|{CHAR}|[()\[\]{{}},]")
CALL = re.compile(r"\b(?:" + "|".join(TOKEN_FUNCTIONS) + r")\s*\(")
DEFINITION = re.compile(r"\b(?:" + "|".join(RUNTIME_TOKEN_FUNCTIONS) + r")\s*\([^()]*\)\s*\{")
WORD_TABLE = re.compile(r"static const char\* const k\w+\[[^\]]*\]\s*=\s*\{(.*?)\};", re.S)
TEXT_TABLE = re.compile(r"\bkSpeechTexts\[\]\s*=\s*\{(.*?)\n\};", re.S)
TEXT = re.compile(r'\{\s*"(\w+)",')
LABEL_TABLE = re.compile(r"\bkSpokenLabels\[\]\s*=\s*\{(.*?)\n\};", re.S)
LABEL = re.compile(r'\{\s*"[^"]*",\s*("[^"]*")\s*\}')


def blank_comments(src: str) -> str:
    """Comments become spaces, newlines kept, so positions and line numbers stay."""
    def blank(m: re.Match) -> str:
        text = m.group(0)
        return text if text[0] in "\"'" else re.sub(r"[^\n]", " ", text)
    return COMMENT_OR_LITERAL.sub(blank, src)


def enclosed(src: str, start: int, stop_at_comma: bool = False) -> str:
    """src from start, just past an opening bracket, to its closing bracket, or
    to the first comma at that level when stop_at_comma is set."""
    depth = 0
    for m in BRACKET_OR_LITERAL.finditer(src, start):
        c = m.group(0)
        if c in "([{":
            depth += 1
        elif c in ")]}":
            if depth == 0:
                return src[start:m.start()]
            depth -= 1
        elif c == "," and depth == 0 and stop_at_comma:
            return src[start:m.start()]
    return src[start:]


def words(literal: str) -> list[str]:
    """The tokens speakToken() looks up for this text."""
    return literal.strip().lower().replace("-", "_").split()


def main() -> None:
    ap = argparse.ArgumentParser(description="Check that the tokens the firmware speaks have a text.")
    ap.add_argument("--src", default=str(HERE.parent), help="Firmware source folder")
    args = ap.parse_args()

    src = Path(args.src)
    table = TEXT_TABLE.search(blank_comments((src / "speech_text.cpp").read_text(encoding="utf-8")))
    texts = set(TEXT.findall(table.group(1))) if table else set()
    if not texts:
        raise SystemExit("No kSpeechTexts in speech_text.cpp")

    spoken: dict[str, tuple[str, int]] = {}  # token -> (file, line) where it is first spoken
    runtime: set[str] = set()  # words from RUNTIME_TOKEN_FUNCTIONS
    for path in sorted([*src.glob("*.cpp"), *src.glob("*.h"), *src.glob("*.ino")]):
        text = blank_comments(path.read_text(encoding="utf-8"))

        def note(literals: str, pos: int) -> None:
            for lit in LITERAL.finditer(literals):
                for w in words(lit.group(1)):
                    spoken.setdefault(w, (path.name, text.count("\n", 0, pos) + 1))

        for call in CALL.finditer(text):
            note(enclosed(text, call.end(), stop_at_comma=True), call.start())
        for definition in DEFINITION.finditer(text):
            for lit in LITERAL.finditer(enclosed(text, definition.end())):
                runtime.update(words(lit.group(1)))
        for table in LABEL_TABLE.finditer(text):
            for label in LABEL.finditer(table.group(1)):
                note(label.group(1), table.start(1) + label.start())
        if path.name == "ui_speech.cpp":
            for table in WORD_TABLE.finditer(text):
                note(table.group(1), table.start(1))

    missing = sorted((at, token) for token, at in spoken.items() if token not in texts)
    for (name, line), token in missing:
        print(f"{name}:{line}: no text for '{token}'")

    by_name = texts & spoken.keys()
    at_run_time = (texts & runtime) - by_name
    rest = texts - by_name - at_run_time
    spelled = {t for t in rest if len(t) == 1}
    unused = sorted(rest - spelled)
    print(f"{len(texts)} texts: {len(by_name)} spoken by name, {len(at_run_time)} at run time, "
          f"{len(spelled)} letters only spelled, {len(unused)} not spoken")
    if unused:
        print(f"Not spoken: {', '.join(unused)}")
    if missing:
        raise SystemExit(1)
    print("OK")


if __name__ == "__main__":
    main()
