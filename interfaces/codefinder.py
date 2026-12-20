# -*- coding: utf-8 -*-
# Finds the students' code: imports every file in the robot_routines/ and robot_behaviours/ folders, so a new file
# works without being added to a list, and reads each one's description and settings from its docstring and arguments
# (for the Robot Tester card and the voice commands). A file with a mistake in it is left out and reported, so it
# can't stop the app.
import importlib, inspect, math, os, re, sys, traceback


#---IMPORTING A FOLDER------------------------------------------------------------------
def import_folder(package, leave=()):
    """
    Imports every .py file in a package's folder again, so changes saved since last time are used.

    Args:
        package (str): The folder, e.g. 'robot_routines'.
        leave (tuple): Files (without .py) that aren't imported again, e.g. ('base',).

    Returns:
        tuple: ({file name without .py: module}, errors). Each error is a dict: see file_error.
    """
    folder = list(sys.modules[package].__path__)[0]
    names = sorted(f[:-3] for f in os.listdir(folder) if f.endswith('.py') and not f.startswith(('_', '.')))
    names = [name for name in names if name not in leave]
    for module in list(sys.modules): # forget the old versions, including files that have been deleted
        if module.startswith(package + '.') and module.split('.')[1] not in leave:
            del sys.modules[module]
    importlib.invalidate_caches()
    modules, errors = {}, []
    for name in names:
        if not name.isidentifier():
            errors.append(file_error(name + '.py', "the file name can only have letters, numbers and _ in it"))
            continue
        try:
            modules[name] = importlib.import_module(f'{package}.{name}')
        except (Exception, SystemExit) as e:
            file, line = where(e, folder)
            errors.append(file_error(file or name + '.py', describe_error(e), line))
    return modules, errors

def file_error(file, message, line=None):
    """What is wrong with a file, for the Robot Tester card."""
    return {'file': file, 'line': line, 'message': message}

def describe_error(error):
    """e.g. "NameError: name 'x' is not defined"."""
    message = error.msg if isinstance(error, SyntaxError) else str(error)
    return f"{type(error).__name__}: {message}"

def where(error, folder):
    """(file name, line number) of the last line in folder that led to an error, or (None, None)."""
    if isinstance(error, SyntaxError) and error.filename and os.path.dirname(error.filename) == folder:
        return os.path.basename(error.filename), error.lineno
    for frame in reversed(traceback.extract_tb(error.__traceback__)):
        if os.path.dirname(frame.filename) == folder:
            return os.path.basename(frame.filename), frame.lineno
    return None, None


def describe_crash(error):
    """The error, with the file and line in the students' folders that caused it."""
    for frame in reversed(traceback.extract_tb(error.__traceback__)):
        folder = os.path.basename(os.path.dirname(frame.filename))
        if folder in ('robot_routines', 'robot_behaviours') and not frame.filename.endswith('base.py'):
            return f"{describe_error(error)} ({folder}/{os.path.basename(frame.filename)}, line {frame.lineno})"
    return describe_error(error)


#---READING DOCSTRINGS AND ARGUMENTS----------------------------------------------------
def describe_function(function):
    """
    Reads a behaviour's or routine's docstring and arguments, for its voice command.

    Returns:
        tuple: (description, parameters) - the first paragraph of the docstring, and JSON schema properties for
               the arguments with a number, text or true/false default (others, e.g. lists, are left out).
    """
    doc = inspect.getdoc(function) or ''
    description = ' '.join(doc.split('\n\n')[0].split()) or function.__name__.replace('_', ' ')
    arg_help = dict(re.findall(r'^\s*(\w+)\s*\([^)]*\):\s*(.+)$', doc, flags=re.MULTILINE))
    parameters = {}
    for name, parameter in inspect.signature(function).parameters.items():
        default = parameter.default
        if name == 'self' or default is inspect.Parameter.empty:
            continue
        if isinstance(default, bool):
            kind = 'boolean'
        elif isinstance(default, (int, float)):
            kind = 'number'
        elif isinstance(default, str):
            kind = 'string'
        else:
            continue
        parameters[name] = {'type': kind}
        if name in arg_help:
            parameters[name]['description'] = arg_help[name].strip()
    return description, parameters

def read_arguments_help(doc):
    """The 'Args:' part of a docstring: {argument: (type, all of its help text)}."""
    found, name, indent = {}, None, 0
    _, _, args = doc.partition('Args:\n')
    for line in args.splitlines():
        if not line.strip() or not line.startswith(' '):
            break # the end of the Args part
        match = re.match(r'(\s+)(\w+)\s*(?:\((.*?)\))?:\s*(.*)$', line)
        depth = len(line) - len(line.lstrip())
        if match and (name is None or depth <= indent):
            name, indent = match[2], depth
            found[name] = (match[3] or '', match[4])
        elif name:
            found[name] = (found[name][0], found[name][1] + ' ' + line.strip())
    return found

def describe_settings(function):
    """
    The settings a function takes, for a form on the dashboard.

    Returns:
        list: One dict per argument: 'name', 'kind' ('number', 'text', 'bool' or 'list'), 'default' (None if there
              isn't one to show), 'required', 'help', and 'choices' (the options named in the help, or []).
    """
    arg_help = read_arguments_help(inspect.getdoc(function) or '')
    settings = []
    for name, parameter in inspect.signature(function).parameters.items():
        if name == 'self' or parameter.kind in (parameter.VAR_POSITIONAL, parameter.VAR_KEYWORD):
            continue
        required = parameter.default is inspect.Parameter.empty
        default = None if required else parameter.default
        written_type, text = arg_help.get(name, ('', ''))
        if isinstance(default, bool) or (default is None and 'bool' in written_type):
            kind = 'bool'
        elif isinstance(default, (int, float)) or (default is None and re.search('int|float', written_type)):
            kind = 'number'
        elif isinstance(default, (list, tuple)) or (default is None and 'list' in written_type):
            kind = 'list'
            default = None if default is None else list(default)
        else:
            kind = 'text'
        choices = list(dict.fromkeys(re.findall(r"'([\w ]+)'", text)))
        if kind != 'text' or len(choices) < 2 or default not in choices or 'e.g.' in text: # examples, not choices
            choices = []
        settings.append({'name': name, 'kind': kind, 'default': default, 'required': required, 'help': text,
                         'choices': choices})
    return settings

def convert_settings(settings, values):
    """
    Turns what was typed on the dashboard into arguments. Anything left blank is left out, so its default is used.

    Args:
        settings (list): From describe_settings.
        values (dict): {name: what was typed (text, or True/False)}.

    Returns:
        dict: The arguments. Raises ValueError, with a message to show, if something can't be used.
    """
    known = {setting['name']: setting for setting in settings}
    for name in values:
        if name not in known:
            raise ValueError(f"There is no setting called {name}")
    arguments = {}
    for name, setting in known.items():
        value = values.get(name)
        if isinstance(value, str):
            value = value.strip()
        if value is None or value == '':
            if setting['required']:
                raise ValueError(f"{name} needs a value")
            continue
        if setting['kind'] == 'bool':
            value = value if isinstance(value, bool) else str(value).lower() in ('true', '1', 'on', 'yes')
        elif setting['kind'] == 'number':
            try:
                value = float(value)
            except (TypeError, ValueError):
                value = math.nan
            if not math.isfinite(value):
                raise ValueError(f"{name} has to be a number")
            value = int(value) if value.is_integer() else value
        elif setting['kind'] == 'list':
            value = [part.strip() for part in str(value).split(',') if part.strip()]
        else:
            value = str(value)
        arguments[name] = value
    return arguments
