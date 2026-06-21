from django.contrib import admin
from .models import PostureSession

@admin.register(PostureSession)
class PostureSessionAdmin(admin.ModelAdmin):
    list_display = ('timestamp', 'score', 'spinal_angle_dev', 'distance_cm', 'state', 'action_taken')
    list_filter = ('state', 'timestamp')
    search_fields = ('notes', 'action_taken')
    date_hierarchy = 'timestamp'