from django.urls import path
from . import views

urlpatterns = [
    path('posture/', views.posture_list, name='posture-list'),
    path('posture/<int:pk>/', views.posture_detail, name='posture-detail'),
]