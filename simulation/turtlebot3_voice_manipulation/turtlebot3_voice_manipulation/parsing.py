"""Turn a sentence into a colour to pick. English and French."""
import re
import unicodedata

VERBS = ['pick', 'grab', 'take', 'get', 'fetch', 'bring',
         'va chercher', 'prends', 'attrape', 'ramasse', 'apporte']
COLOURS = {'red': 'red', 'blue': 'blue', 'green': 'green',
           'rouge': 'red', 'bleu': 'blue', 'vert': 'green'}
OBJECTS = ['cube', 'block', 'box', 'bloc', 'boite']


def _first(text, words):
    """Return the first word of the list found as a whole word in the text."""
    return next((w for w in words if re.search(rf'\b{w}\b', text)), None)


def parse(sentence):
    """Return 'red', 'blue' or 'green', or None if this is not a pick command."""
    text = unicodedata.normalize('NFKD', sentence.lower())
    text = ''.join(c for c in text if not unicodedata.combining(c))
    colour = _first(text, COLOURS)
    if _first(text, VERBS) and _first(text, OBJECTS) and colour:
        return COLOURS[colour]
    return None
