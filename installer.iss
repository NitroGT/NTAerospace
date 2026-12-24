#ifndef AppVer
  #define AppVer "0.2.0"
#endif
[Setup]
AppId=NTAerospace
AppName=NTAerospace
AppVersion={#AppVer}
AppPublisher=NTAerospace
DefaultDirName={autopf}\NTAerospace
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
OutputBaseFilename=NTAerospace-Setup
ChangesAssociations=yes
SetupIconFile=app.ico
UninstallDisplayIcon={app}\ntaerospace.exe
InfoBeforeFile=notice.txt
[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"
[Files]
Source: "target\release\ntaerospace.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "MicrosoftEdgeWebview2Setup.exe"; DestDir: "{tmp}"; Flags: deleteafterinstall
[Icons]
Name: "{autoprograms}\NTAerospace"; Filename: "{app}\ntaerospace.exe"
Name: "{autodesktop}\NTAerospace"; Filename: "{app}\ntaerospace.exe"; Tasks: desktopicon
[Registry]
Root: HKA; Subkey: "Software\Classes\.nta"; ValueType: string; ValueData: "NTAerospace.Project"; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\NTAerospace.Project"; ValueType: string; ValueData: "NTAerospace project"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\NTAerospace.Project\DefaultIcon"; ValueType: string; ValueData: "{app}\ntaerospace.exe,0"
Root: HKA; Subkey: "Software\Classes\NTAerospace.Project\shell\open\command"; ValueType: string; ValueData: """{app}\ntaerospace.exe"" ""%1"""
[Run]
Filename: "{tmp}\MicrosoftEdgeWebview2Setup.exe"; Parameters: "/silent /install"; StatusMsg: "Installing Microsoft WebView2..."; Check: NeedsWebView2
Filename: "{app}\ntaerospace.exe"; Description: "Open NTAerospace"; Flags: nowait postinstall skipifsilent
[Code]
function HasWebView2(Root: Integer; Key: String): Boolean;
var V: String;
begin
  Result := RegQueryStringValue(Root, Key, 'pv', V) and (V <> '') and (V <> '0.0.0.0');
end;
function NeedsWebView2: Boolean;
var Id: String;
begin
  Id := 'Microsoft\EdgeUpdate\Clients\{F3017226-FE2A-4295-8BDF-00C3A9A7E4C5}';
  Result := not (HasWebView2(HKLM32, 'SOFTWARE\' + Id) or HasWebView2(HKCU, 'Software\' + Id));
end;
