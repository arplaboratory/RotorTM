%% PolyFly for MATLAB Online
% Click Run to open the Workbench. First use clones the lab's PolyFly
% branch into MATLAB Drive and downloads CasADi with IPOPT. Subsequent
% launches reuse that copy and leave local edits and results in place.
% In the Workbench, click Check / plan, choose a view and click Run.
cd(polyflyFolder());
run("examples/demo_workbench.m")

function folder = polyflyFolder()
    url = "https://github.com/arplaboratory/RotorTM.git";
    branch = "users/edison/add_polyfly";
    folder = fullfile(matlabdrive, "RotorTM-PolyFly-Git");
    if ~isfolder(folder)
        fprintf("Cloning %s from %s into %s ...\n", branch, url, folder);
        gitclone(url, folder, Branch=branch, SingleBranch=true);
    end

    % Only run the expected checkout. Never reset or replace another folder.
    assert(isfolder(fullfile(folder, ".git")), "PolyFly:FolderConflict", ...
        "The folder %s already exists without a Git checkout. Choose a different folder name in this launcher.", folder);
    repo = gitrepo(folder);
    origin = repo.Remotes([repo.Remotes.Name] == "origin");
    assert(isscalar(origin) && origin.URL == url && ...
        ~isempty(repo.CurrentBranch) && repo.CurrentBranch.Name == branch, ...
        "PolyFly:WrongCheckout", "Expected %s on branch %s. Check the repository in %s.", url, branch, folder);
    assert(isfile(fullfile(folder, "examples", "demo_workbench.m")), ...
        "PolyFly:MissingWorkbench", "Missing Workbench in %s. Check this copy in Source Control.", folder);
end
