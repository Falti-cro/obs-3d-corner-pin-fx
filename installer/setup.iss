#ifndef PluginVersion
  #define PluginVersion "0.2.0"
#endif

[Setup]
AppId={{6D6DDF4B-2D20-4D0A-8A19-3D4E7F9B8C21}
AppName=3D Corner Pin FX
AppVersion={#PluginVersion}
AppPublisher=Falti-cro
DefaultDirName={autopf}\obs-studio
DefaultGroupName=3D Corner Pin FX
UninstallDisplayIcon={app}\obs-plugins\64bit\obs-3d-corner-pin-fx.dll
OutputDir=..\installer-output
OutputBaseFilename=3D-Corner-Pin-FX-Setup-v{#PluginVersion}
Compression=lzma2
SolidCompression=yes
WizardStyle=modern
ArchitecturesAllowed=x64
ArchitecturesInstallIn64BitMode=x64
PrivilegesRequired=admin
DisableProgramGroupPage=yes
CloseApplications=yes
RestartApplications=no

[Files]
Source: "..\stage\obs-plugins\64bit\obs-3d-corner-pin-fx.dll"; DestDir: "{app}\obs-plugins\64bit"; Flags: ignoreversion

[Messages]
WelcomeLabel2=This will install 3D Corner Pin FX for OBS Studio.\n\nPlease close OBS Studio before continuing.
