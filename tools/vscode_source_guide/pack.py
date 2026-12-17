#!/usr/bin/env python3
"""Pack the AV Source Guide extension into a .vsix without Node or vsce.

A .vsix is a zip: [Content_Types].xml, extension.vsixmanifest and the extension's files under
extension/. Identity and version come from package.json.

Usage: pack.py OUT.vsix
"""
import json
import os
import sys
import zipfile
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
FILES = ['package.json', 'extension.js', 'README.md']

CONTENT_TYPES = '''<?xml version="1.0" encoding="utf-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension=".json" ContentType="application/json"/>
  <Default Extension=".js" ContentType="application/javascript"/>
  <Default Extension=".md" ContentType="text/markdown"/>
  <Default Extension=".vsixmanifest" ContentType="text/xml"/>
</Types>
'''


def manifest(pkg):
    """The extension.vsixmanifest for package.json's identity, engine and extension kind.

    Args:
        pkg: the parsed package.json.
    Returns:
        the manifest XML text.
    """
    def e(key):
        return escape(str(pkg[key]))
    kind = ','.join(pkg.get('extensionKind', []))
    return f'''<?xml version="1.0" encoding="utf-8"?>
<PackageManifest Version="2.0.0" xmlns="http://schemas.microsoft.com/developer/vsx-schema/2011">
  <Metadata>
    <Identity Language="en-US" Id="{e('name')}" Version="{e('version')}" Publisher="{e('publisher')}"/>
    <DisplayName>{e('displayName')}</DisplayName>
    <Description xml:space="preserve">{e('description')}</Description>
    <Properties>
      <Property Id="Microsoft.VisualStudio.Code.Engine" Value="{escape(pkg['engines']['vscode'])}"/>
      <Property Id="Microsoft.VisualStudio.Code.ExtensionKind" Value="{escape(kind)}"/>
    </Properties>
  </Metadata>
  <Installation>
    <InstallationTarget Id="Microsoft.VisualStudio.Code"/>
  </Installation>
  <Dependencies/>
  <Assets>
    <Asset Type="Microsoft.VisualStudio.Code.Manifest" Path="extension/package.json" Addressable="true"/>
  </Assets>
</PackageManifest>
'''


def main():
    """Write the .vsix named on the command line."""
    if len(sys.argv) != 2:
        sys.exit(__doc__.strip().splitlines()[-1])
    with open(os.path.join(HERE, 'package.json'), encoding='utf-8') as f:
        pkg = json.load(f)
    with zipfile.ZipFile(sys.argv[1], 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', CONTENT_TYPES)
        z.writestr('extension.vsixmanifest', manifest(pkg))
        for name in FILES:
            z.write(os.path.join(HERE, name), 'extension/' + name)
    print(f"packed {pkg['publisher']}.{pkg['name']} {pkg['version']} into {sys.argv[1]}")


if __name__ == '__main__':
    main()
