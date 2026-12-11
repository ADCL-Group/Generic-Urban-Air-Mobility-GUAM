function scale_prop_coef_8x4p5(scaling_factor)
    % Propeller data taken from the UIUC propeller data base

    funcDir = fileparts(mfilename('fullpath'));
    csvFolder = fullfile(funcDir, 'APC_8x4E_CSVs');
    
    files = { ...
        'apce_8x4_2792rd_4001.csv', ...
        'apce_8x4_2793rd_5011.csv', ...
        'apce_8x4_2794rd_6007.csv', ...
        'apce_8x4_2795rd_7025.csv', ...
        'apce_8x4_2796rd_7011.csv'  ...
    };

    J  = [];
    Ct = [];
    Cp = [];
    
    for i = 1:length(files)
        filePath = fullfile(csvFolder, files{i});
        
        % readmatrix handles CSV headers automatically (MATLAB R2019a+)
        if exist('readmatrix', 'file')
            data = readmatrix(filePath);
        else
            raw = importdata(filePath);
            data = raw.data;
        end
        
        J  = [J;  data(:, 1)];
        Ct = [Ct; data(:, 2)];
        Cp = [Cp; data(:, 3)];
    end

    pitch_factor = 4.5 / 4.0; % Pitch Correction (8x4 -> 8x4.5)
    
    Ct_pitch = Ct * pitch_factor;
    Cp_pitch = Cp * pitch_factor;
    
    Re_factor = scaling_factor^1.5;
    Ct_scaled = Ct_pitch * (Re_factor^(-0.2));
    Cp_scaled = Cp_pitch * (Re_factor^(-0.1));
    
    Ct_p_scaled = polyfit(J, Ct_scaled, 2);
    Cp_p_scaled = polyfit(J, Cp_scaled, 2);
    
    % Output formatted matrix [Ct_coefficients, Cp_coefficients]
    APCE_8x4p5_scaled_coef = [Ct_p_scaled', Cp_p_scaled'];
    
    % Save .mat output
    save(fullfile(funcDir, 'APCE_8x4p5_scaled_coef.mat'), 'APCE_8x4p5_scaled_coef');
end