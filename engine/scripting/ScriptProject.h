#pragma once
// ScriptProject (Stage 8): the C# side of a NEXUS project folder: <root>/Scripts/*.cs + Game.csproj, a source scanner (class + public field names for the editor
// when no assembly is loaded), a script template, and a build runner that executes an external build command (default "dotnet build") and parses MSBuild/Roslyn
// diagnostics ("file(line,col): error CS1002: message") into structured errors for the console / editor panel.
// NOTHING here compiles C#: the build runs the real toolchain when it exists on the machine; on iOS / Windows the runner is compiled out (iOS cannot spawn processes;
// scripts are built on the desktop and shipped as a NativeAOT static library, see docs/SCRIPTING.md).
#include "core/Json.h"
#include <string>
#include <vector>
namespace nx::script {
struct SourceField { std::string name, type /* bool|int|float|string|vec3|color|object|unsupported */, csType, initializer; };
struct SourceClass { std::string name, baseClass, file; int line=0; std::vector<SourceField> fields; };
struct Diagnostic { std::string file; int line=0, column=0; std::string severity /* error|warning */, code, message; };
struct BuildResult { bool ran=false, ok=false; int exitCode=-1; std::string command, output, error; std::vector<Diagnostic> diagnostics; int errors=0, warnings=0; };
struct ScanResult { std::vector<SourceClass> classes; std::vector<std::string> files; };

bool isValidClassName(const std::string& n);                       // C# identifier, not a keyword, <= 64 chars
std::vector<SourceClass> scanSource(const std::string& text,const std::string& file);   // classes deriving from NexusBehaviour (other classes are ignored)
std::vector<Diagnostic> parseDiagnostics(const std::string& buildOutput);               // de-duplicated (MSBuild prints each error twice)
std::string scriptTemplate(const std::string& className);
std::string csprojTemplate(const std::string& engineAssemblyPath);

class ScriptProject {
public:
  explicit ScriptProject(std::string root=""): root_(std::move(root)) {}
  void setRoot(const std::string& r){ root_=r; }
  const std::string& root()const{ return root_; }
  std::string scriptsDir()const; std::string csprojPath()const;
  ScanResult scan()const;                                           // every .cs under Scripts/ (recursive), sorted
  // Creates Scripts/<Name>.cs from the template (never overwrites) and Game.csproj when missing. Returns the project-relative path or "" + *err.
  std::string createScript(const std::string& name,std::string* err=nullptr);
  bool ensureProjectFiles(std::string* err=nullptr);                // Scripts/Game.csproj (+ Scripts/.gitignore for bin/ obj/)
  std::string buildCommand;                                         // empty = default for csprojPath()
  std::string engineAssemblyPath="../../scripting/csharp/Nexus.Engine/bin/Release/net8.0/Nexus.Engine.dll";   // referenced by the generated csproj
  std::string outputAssembly()const;                                // where the default build puts Game.dll
  BuildResult build()const;                                         // runs buildCommand (blocking); compiled out on iOS / Windows (returns ran=false + error)
  static bool buildSupported();
private:
  std::string root_;
};
}
