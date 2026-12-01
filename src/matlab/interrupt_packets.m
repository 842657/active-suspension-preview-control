function [raw,valid]=interrupt_packets(ideal,lengths_ms)
raw=ideal;valid=true(size(raw));stops=[630,1000];
for j=1:2
    indices=stops(j)-lengths_ms(j)/10+1:stops(j);
    raw(indices,:)=repmat(ideal(indices(1)-1,:),numel(indices),1);
    valid(indices,:)=false;
end
end
