"""Translate NavLab terminal messages only. navlab.sh selects the language."""
import gettext
import os
from pathlib import Path


def translations():
    if os.environ.get('NAVLAB_LANG') == 'zh':
        with Path(__file__).with_name('zh.mo').open('rb') as catalog:
            return gettext.GNUTranslations(catalog)
    return gettext.NullTranslations()


tr = translations().gettext
