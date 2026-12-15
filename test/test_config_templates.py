#!/usr/bin/env python
# Parse the machine configs and the shared macro files the way Klipper
# does, and compile every g-code template in them.
#
# None of these files can be booted here: they name real MCU pins and
# include files that live on the printer rather than in the repo.  That
# is exactly why this test exists - a macro in printers/turn-v4 or
# printers/turn-rot is otherwise only ever checked by the machine.
#
# The subtle one it catches is the interaction between Klipper's config
# parser and Jinja.  Klipper reads with inline_comment_prefixes=(';','#'),
# so everything from a whitespace-preceded '#' to the end of the line is
# gone before the template is compiled.  A Jinja comment therefore cannot
# be used in a config file at all: "{# ... #}" loses its " #}" and leaves
# the comment unterminated, which fails at config load on the machine.
#
# Copyright (C) 2026  Turn-Motion
# This file may be distributed under the terms of the GNU GPLv3 license.
import ast, configparser, glob, os, sys

import jinja2

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')

FILES = (['config/turn-client-macros.cfg', 'config/rotary-axis.cfg']
         + sorted(glob.glob(os.path.join(ROOT, 'printers/*/*.cfg')))
         + sorted(glob.glob(os.path.join(ROOT, 'sim/*.cfg'))))

# Any option whose name ends in "gcode" holds a template: gcode,
# on_error_gcode, activate_gcode, resume_gcode and the rest.
def is_template(option):
    return option == 'gcode' or option.endswith('_gcode')

def check(path):
    rel = os.path.relpath(path, ROOT).replace(os.sep, '/')
    # The same parser Klipper uses (configfile.py).
    parser = configparser.RawConfigParser(
        strict=False, inline_comment_prefixes=(';', '#'))
    with open(path) as f:
        parser.read_file(f, rel)
    # The same delimiters gcode_macro.py uses - single braces for an
    # expression, not Jinja's default double.
    env = jinja2.Environment('{%', '%}', '{', '}')
    problems = []
    templates = 0
    variables = 0
    for section in parser.sections():
        for option in parser.options(section):
            value = parser.get(section, option)
            if is_template(option):
                templates += 1
                try:
                    env.from_string(value)
                except Exception as e:
                    problems.append("[%s] %s: %s" % (section, option, e))
            elif option.startswith('variable_'):
                variables += 1
                try:
                    ast.literal_eval(value)
                except Exception as e:
                    problems.append("[%s] %s: not a python literal (%s)"
                                    % (section, option, e))
    return rel, len(parser.sections()), templates, variables, problems

def main():
    seen = failed = 0
    for entry in FILES:
        path = entry if os.path.isabs(entry) else os.path.join(ROOT, entry)
        if not os.path.exists(path):
            sys.exit("missing config: %s" % (entry,))
        rel, sections, templates, variables, problems = check(path)
        seen += 1
        print("%-42s %3d sections %3d templates %3d variables"
              % (rel, sections, templates, variables))
        for p in problems:
            failed += 1
            print("    FAIL %s" % (p,))
    if failed:
        sys.exit("%d template or variable problems" % (failed,))
    print("\nOK - %d config files parse and every template compiles" % (seen,))

if __name__ == '__main__':
    main()
