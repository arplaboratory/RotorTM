# Generate deep links only after the example files exist on a public default branch.
param(
    [Parameter(Mandatory)][ValidatePattern('^[\w.-]+/[\w.-]+$')][string]$Repository,
    [switch]$Preview
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$path = Join-Path $root 'README.md'
$readme = [IO.File]::ReadAllText($path)
$scripts = [regex]::Matches($readme, '(?m)^\| \[[^\]]+\]\((examples/demo_\w+\.m)\)')
if ($scripts.Count -ne 4) { throw 'Expected four MATLAB examples in README.md.' }
if (!$Preview) {
    $api = "https://api.github.com/repos/$Repository"
    $repo = Invoke-RestMethod $api
    $branch = [uri]::EscapeDataString($repo.default_branch)
    $head = Invoke-RestMethod "$api/commits/$branch"
    $tree = Invoke-RestMethod "$api/git/trees/$($head.commit.tree.sha)?recursive=1"
    $required = @('setup_polyfly_online.m','examples/data/single.mat','examples/data/forest.mat',
                  'polyfly/pf_online_example.m','polyfly/pf_plot_results.m')
    foreach ($match in $scripts) { $required += $match.Groups[1].Value }
    foreach ($file in $required) {
        $local = git -C $root hash-object -- $file
        $remote = $tree.tree | Where-Object path -CEQ $file
        if (!$local -or $remote.sha -ne $local) { throw "Missing or outdated $file on $Repository ($branch)." }
    }
}
$lines = foreach ($match in $scripts) {
    $file = $match.Groups[1].Value
    $name = [IO.Path]::GetFileNameWithoutExtension($file)
    "$name [![Open in MATLAB Online][online-badge]](https://matlab.mathworks.com/open/github/v1?repo=$Repository&file=$file)"
}
if ($Preview) { $lines; return }
$readme = $readme -replace '(?m)Command from the project root \|(?=\r?$)','Command from the project root | Open and click Run |'
$readme = $readme -replace '(?m)^\| --- \| --- \| --- \|(?=\r?\n\| \[Single obstacle\])','| --- | --- | --- | --- |'
foreach ($line in $lines) {
    $name,$link = $line -split ' ',2
    $pattern = '(?m)^(\| .*?\(examples/' + $name + '\.m\).*?\x60 \|)[^\r\n]*'
    $readme = $readme -replace $pattern, ('$1 ' + $link + ' |')
}
if ([regex]::Matches($readme,'open/github/v1\?repo=').Count -ne 4) { throw 'Could not generate all four links.' }
[IO.File]::WriteAllText($path,$readme,[Text.UTF8Encoding]::new($false))
