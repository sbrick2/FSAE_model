function driver = resolveDriverControlSwitches(driver)
%RESOLVEDRIVERCONTROLSWITCHES Validate switches and normalize supported features.
arguments
    driver (1,1) struct
end
defaults = struct('EnableTV',true,'EnableTC',true,'EnableRegen',true);
for name = string(fieldnames(defaults)).'
    if ~isfield(driver,name)
        driver.(name) = defaults.(name);
    end
    assert(islogical(driver.(name)) && isscalar(driver.(name)), ...
        'FSAE:Control:InvalidSwitch','Driver.%s 必须为 logical 标量。',name);
end
if isfield(driver,'Model')
    model=lower(string(driver.Model));
    if any(model==["ltv_mpc","braking_test"]),driver.EnableTV=false;end
    if model=="reference_speed",driver.EnableTC=false;end
end
end
