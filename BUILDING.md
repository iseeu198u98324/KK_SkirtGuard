# Build from source

Needs Windows (the built-in .NET Framework 4 C# compiler is used) and an installed Koikatsu with BepInEx and KKAPI, for the reference assemblies. No game files are included in this repository.

```powershell
./test.ps1
./build.ps1 -GameRoot 'C:\path\to\Koikatsu'
```

Or set `KOIKATSU_ROOT` once and leave `-GameRoot` off. The output is `bin/KK_SkirtGuard.dll`.

- `./build.ps1 -Install` copies the DLL into the game's `BepInEx/plugins/KK_SkirtGuard`.
- `./package.ps1` runs the tests, builds and writes the release ZIP to `dist/`.
- `./build.ps1 -AssemblyName KK_SkirtGuard.Dev1` builds a uniquely named DLL for live reloading in a running game (Unity keeps an assembly with the same name cached). Never install a `.Dev` DLL.

`test.ps1` compiles `src/Core` with `tests/Program.cs` and runs the numerical tests (collision, swept contacts, correction history, recovery, ownership, garment detection and topology). They need no game files.
