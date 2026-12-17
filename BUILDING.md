# Build from source

Needs Windows (the built-in .NET Framework 4 C# compiler is used) and an installed Koikatsu with BepInEx and KKAPI, for the reference assemblies. To also compile the optional native AVX2 cloth accelerator (`SkirtGuardNative.dll`), install Visual Studio C++ Build Tools (x64, `vcvars64.bat`); without them, `build.ps1` skips the native DLL with a warning and the plugin falls back to C#. No game files are included in this repository.

```powershell
./test.ps1
./build.ps1 -GameRoot 'C:\path\to\Koikatsu'
```

Or set `KOIKATSU_ROOT` once and leave `-GameRoot` off. The outputs are `bin/KK_SkirtGuard.dll` (compiled with `/unsafe+`) and, when MSVC is installed, `bin/SkirtGuardNative.dll` (statically linked CRT via `native/build_native.ps1`).

- `./build.ps1 -Install` copies the built DLLs into the game's `BepInEx/plugins/KK_SkirtGuard`.
- `./package.ps1` runs the tests, builds and writes the release ZIP to `dist/`.
- `./build.ps1 -AssemblyName KK_SkirtGuard.Dev1` builds a uniquely named DLL for live reloading in a running game (Unity keeps an assembly with the same name cached). Never install a `.Dev` DLL.

`test.ps1` compiles `src/Core` with `tests/Program.cs` and runs the numerical tests (collision, swept contacts, correction history, recovery, ownership, garment detection and topology). They need no game files.
