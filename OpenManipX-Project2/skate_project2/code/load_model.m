function [p, pf] = load_model()

    % Load from this file's folder so it works from any current directory
    codeDir = fileparts(mfilename('fullpath'));
    R = load(fullfile(codeDir, 'identification_result.mat'));

    p  = [R.p(1:6); R.x_opt_vec(1:16); R.id_info.g];
    pf = R.x_opt_vec(17:20);
end
