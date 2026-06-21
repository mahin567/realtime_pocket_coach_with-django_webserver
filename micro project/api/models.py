from django.db import models
from django.utils import timezone

class PostureSession(models.Model):
    timestamp = models.DateTimeField(default=timezone.now)
    score = models.IntegerField(default=70)
    spinal_angle_dev = models.FloatField(default=0.0)
    distance_cm = models.FloatField(default=0.0)
    state = models.CharField(max_length=20, default="GOOD")
    action_taken = models.TextField(blank=True)
    notes = models.TextField(blank=True)

    class Meta:
        ordering = ['-timestamp']

    def __str__(self):
        return f"{self.timestamp.strftime('%Y-%m-%d %H:%M')} - Score: {self.score} | {self.state}"