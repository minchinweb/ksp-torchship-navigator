# KSP Brachistochrone Navigator

A planner for constant-acceleration (brachistochrone) burns in Kerbal Space Program.

Work in progress. See [docs/DESIGN.md](docs/DESIGN.md) for scope and design.

## Build

- Solver tests: `dotnet test tests/BrachistochroneSolver.Tests -c Release`
- Mod: `dotnet build mod/BrachistochroneNavigator -c Release` (deploys the DLL to the clean KSP copy at `KSP-dev-stock\` in this repository, not tracked by git)
