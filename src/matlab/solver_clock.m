function ms=solver_clock(enabled)
coder.cinclude('solver_clock.h');ms=0;if enabled,ms=coder.ceval('solver_millis');end
end
