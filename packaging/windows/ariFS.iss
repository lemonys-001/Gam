; ariFS Windows installer (Inno Setup 6)
#define MyAppName "ariFS"
#define MyAppVersion "1.0.0"
#define MyAppPublisher "ariFS Project"
#define MyAppExeName "ariFS.exe"

[Setup]
AppId={{7E2A4C91-5B3D-4E8F-A1C6-2D9B4F7E5013}
AppName={#MyAppName}
AppVersion={#MyAppVersion}
AppPublisher={#MyAppPublisher}
DefaultDirName={autopf}\ariFS
DefaultGroupName=ariFS
DisableProgramGroupPage=yes
OutputDir=..\..\dist
OutputBaseFilename=ariFS-Setup
Compression=lzma
SolidCompression=yes
WizardStyle=modern
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"; GroupDescription: "Additional shortcuts:"; Flags: unchecked

[Files]
Source: "..\..\build\windows\Release\ariFS.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\build\windows\Release\SDL3.dll"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{group}\ariFS"; Filename: "{app}\{#MyAppExeName}"
Name: "{autodesktop}\ariFS"; Filename: "{app}\{#MyAppExeName}"; Tasks: desktopicon

[Run]
Filename: "{app}\{#MyAppExeName}"; Description: "Launch ariFS"; Flags: nowait postinstall skipifsilent
