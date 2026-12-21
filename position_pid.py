"""Encoder feedback trim for the existing servo position loop. Units: ticks, seconds."""
class PositionPID:
    def __init__(self,kp=.22,ki=.65,kd=.018):
        self.kp,self.ki,self.kd=kp,ki,kd
        self.reset()

    def reset(self):
        self.integral=self.velocity=self.trim=0
        self.last=None

    def update(self,goal,actual,now,low,high):
        error=goal-actual
        if self.last is None:
            self.last=(now,actual)
            return goal
        stamp,previous=self.last
        dt=now-stamp
        if dt<.015:return goal+self.trim
        self.last=(now,actual)
        dt=min(.2,dt)
        self.velocity=.75*self.velocity+.25*(actual-previous)/dt
        lower=max(-12,low-goal)
        upper=min(12,high-goal)
        if abs(error)<=1:return goal+self.trim
        # Derivative on measurement avoids a kick on target changes.
        pd=self.kp*error-self.kd*self.velocity
        proposed=self.integral+self.ki*error*dt
        if not ((pd+proposed>upper and error>0) or (pd+proposed<lower and error<0)):
            self.integral=max(lower,min(upper,proposed))
        desired=round(max(lower,min(upper,pd+self.integral)))
        self.trim+=max(-2,min(2,desired-self.trim))
        return goal+self.trim
