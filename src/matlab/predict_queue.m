function [predicted,held,preview]=predict_queue(state,force,commands,tick,delay,preview,model,physics)
predicted=state;held=force;
for step=1:delay-1
    slope=(preview(2)-preview(1))/physics.Ts;
    for half=0:1
        start=preview(1)+half*.005*slope;
        predicted=model.A*predicted+model.Bf*held+model.Bz*start+model.Bv*slope;
    end
    issued=tick-delay+step;
    held=0;
    if issued>=1,held=physics.Fmax*commands(issued);end
    preview=[preview(2:end);preview(end)];
end
end
