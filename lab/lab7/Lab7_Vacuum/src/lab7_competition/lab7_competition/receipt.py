"""A passage is counted only after the fixed chute-exit ROI becomes clear again."""
class PassageCounter:
    def __init__(self,low,high,samples):
        if not 0<=low<high<=1 or samples<1:
            raise ValueError('Invalid receipt thresholds or debounce samples')
        self.low,self.high,self.samples=low,high,int(samples)
        self.count=0
        self.state='unprimed'
        self.streak=0

    def observe(self,fraction):
        if self.state=='armed':
            condition=fraction>=self.high
            next_state='blocked'
        else:
            condition=fraction<=self.low
            next_state='armed'
        self.streak=self.streak+1 if condition else 0
        if self.streak>=self.samples:
            if self.state=='blocked':
                self.count+=1
            self.state=next_state
            self.streak=0
        return None if self.state=='unprimed' else self.count
